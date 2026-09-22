// SPDX-License-Identifier: GPL-2.0

//! Rust virtio RNG driver.
//!
//! Equivalent to `drivers/char/hw_random/virtio-rng.c`.

use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use core::cell::UnsafeCell;

use kernel::{
    device::{Bound, Core},
    dma::CoherentAllocation,
    hwrng::{HwRng, HwRngOptions, HwRngRegistration},
    prelude::*,
    sync::Completion,
    virtio::{
        self,
        virtqueue::Token,
        VirtQueue,
        VirtqueueInfo,
        Virtqueues,
    },
};

/// Size of the DMA buffer used to receive random bytes from the device.
const DATA_SIZE: usize = 32;

kernel::virtio_device_table!(
    VIRTIO_RNG_TABLE,
    MODULE_VIRTIO_RNG_TABLE,
    <VirtioRngDriver as virtio::Driver>::IdInfo,
    [(virtio::DeviceId::new(virtio::VirtioID::Rng), ())]
);

kernel::module_virtio_driver! {
    type: VirtioRngDriver,
    name: "rust_virtio_rng",
    authors: ["Matteo"],
    description: "Rust virtio RNG driver",
    license: "GPL v2",
}

#[pin_data(PinnedDrop)]
struct VirtioRngDriver {
    hwrng: UnsafeCell<Option<Pin<KBox<HwRngRegistration<Self>>>>>,
    #[pin]
    vqs: Virtqueues,
    #[pin]
    have_data: Completion,
    data: UnsafeCell<Option<CoherentAllocation<u8>>>,
    data_avail: AtomicU32,
    data_idx: AtomicU32,
    removed: AtomicBool,
}

#[pinned_drop]
impl PinnedDrop for VirtioRngDriver {
    fn drop(self: Pin<&mut Self>) {
        // hwrng is automatically unregistered when dropped.
        // vqs are automatically freed when dropped.
        pr_info!("rust_virtio_rng: removed\n");
    }
}

impl virtio::Driver for VirtioRngDriver {
    type IdInfo = ();
    const ID_TABLE: virtio::IdTable<Self::IdInfo> = &VIRTIO_RNG_TABLE;

    fn probe(vdev: &virtio::Device<Core>) -> impl PinInit<Self, Error> {
        let vqs_info = [VirtqueueInfo::new(c"input", false, Some(vq_callback))];

        try_pin_init!(Self {
            hwrng: UnsafeCell::new(None),
            removed: AtomicBool::new(false),
            data_avail: AtomicU32::new(0),
            data_idx: AtomicU32::new(0),
            have_data <- Completion::new(),
            vqs <- {
                let vqs = vdev.find_vqs(&vqs_info)?;
                Ok::<_, Error>(vqs)
            },
            data: UnsafeCell::new(None),
        })
    }

    fn init(
        &self,
        vdev: &virtio::Device<Bound>,
    ) -> Result {
        let data =
            CoherentAllocation::<u8>::alloc_coherent(
                vdev.dma_device()?,
                DATA_SIZE,
                GFP_KERNEL,
            )?;

        // SAFETY:
        // init() runs once before the hwrng is registered and before
        // the buffer is exposed to the device.
        unsafe {
            *self.data.get() = Some(data);
        }

        self.request_entropy()?;

        pr_info!("rust_virtio_rng: ready\n");

        Ok(())
    }

    fn scan(_dev: &virtio::Device<Bound>, this: Pin<&Self>) {
        pr_info!("rust_virtio_rng: scan\n");

        let opts = HwRngOptions {
            name: c"virtio_rng",
            quality: 1024,
        };

        match KBox::pin_init(
            HwRngRegistration::<Self>::register(opts, &*this as *const Self),
            GFP_KERNEL,
        ) {
            Ok(reg) => {
                // SAFETY:
                // hwrng is protected by UnsafeCell and scan() is called once.
                unsafe { *this.hwrng.get() = Some(reg); }

                pr_info!("rust_virtio_rng: hwrng registered\n");
            }
            Err(e) => pr_err!("rust_virtio_rng: hwrng_register failed: {e:?}\n"),
        }
    }

    fn remove(_vdev: &virtio::Device<Core>, this: Pin<&Self>) {
        this.removed.store(true, Ordering::Release);
        this.data_avail.store(0, Ordering::Release);
        this.data_idx.store(0, Ordering::Release);
        this.have_data.complete();
        // SAFETY:
        // hwrng is protected by UnsafeCell and remove() is called once.
        unsafe { *this.hwrng.get() = None; }
        pr_info!("rust_virtio_rng: removing\n");
    }
}

impl VirtioRngDriver {
    /// Get a reference to the input virtqueue.
    #[inline]
    fn vq(&self) -> &VirtQueue {
        &self.vqs[0]
    }

    /// Returns the persistent DMA buffer.
    fn data(&self) -> Result<&CoherentAllocation<u8>> {
        unsafe {
            (&*self.data.get())
                .as_ref()
                .ok_or(ENODEV)
        }
    }

    /// Submit a buffer to the virtqueue to receive random bytes.
    fn request_entropy(&self) -> Result {
        pr_info!("rust_virtio_rng: request_entropy\n");

        let data = self.data()?;

        self.have_data.reinit();
        self.data_idx.store(0, Ordering::Release);

        let token = Token::new(0);

        // SAFETY:
        // - `data` is a persistent coherent DMA allocation.
        // - its DMA mapping remains valid until driver teardown.
        // - this buffer is not reused by the CPU as a DMA target until
        //   get_buf() has returned the request.
        unsafe {
            self.vq().add_inbuf(
                data.dma_handle(),
                DATA_SIZE as u32,
                token,
            )?;
        }

        pr_info!("rust_virtio_rng: after add_inbuf\n");
        if !self.vq().kick() {
            pr_err!("rust_virtio_rng: virtqueue kick failed\n");
            return Err(EIO);
        }
        pr_info!("rust_virtio_rng: device kicked\n");
        Ok(())
    }

    fn copy_data(&self, buf: &mut [u8]) -> usize {
        let avail = self.data_avail.load(Ordering::Acquire).min(DATA_SIZE as u32) as usize;
        let idx = self.data_idx.load(Ordering::Acquire) as usize;

        if idx >= avail {
            return 0;
        }

        let remaining = (avail - idx) as usize;
        let n = remaining.min(buf.len());

        let Ok(data) = self.data() else {
            return 0;
        };

        /*
         * Keep the CPU reference to DMA memory in a limited scope.
         *
         * At this point get_buf() has already reclaimed the request,
         * therefore the device no longer owns this descriptor/buffer.
         */
        {
            // SAFETY:
            // `get_buf()` has already returned this request, therefore the
            // device no longer accesses the completed buffer while this slice
            // is live. The buffer is requeued only after this scope ends.
            let src = match unsafe {
                data.as_slice(idx, n)
            } {
                Ok(src) => src,
                Err(_) => return 0,
            };

            buf[..n].copy_from_slice(src);
        }

        for i in 0..n {
            pr_info!("copy_data byte[{}] = {:02x}\n", i, buf[i]);
        }

        let new_idx = idx + n as usize;
        self.data_idx.store(new_idx as u32, Ordering::Release);

        // Buffer completely consumed: queue the next request.
        if (new_idx as usize) >= avail {
            self.data_avail.store(0, Ordering::Release);

            if let Err(e) = self.request_entropy() {
                pr_err!("rust_virtio_rng: request_entropy failed: {e:?}\n");
            }
        }

        n
    }
}

// SAFETY: HwRng subsystems ensures thread-safety by calling the read() method with a single thread at a time.
unsafe impl Send for VirtioRngDriver {}
unsafe impl Sync for VirtioRngDriver {}

#[vtable]
impl HwRng for VirtioRngDriver {
    fn read(this: &Self, buf: &mut [u8], wait: bool) -> Result<usize> {
        pr_info!("rust_virtio_rng: read\n");
        loop {
            if this.removed.load(Ordering::Acquire) {
                return Err(ENODEV);
            }

            let n = this.copy_data(buf);

            pr_info!("rust_virtio_rng: read {}\n", n);

            if n != 0 {
                return Ok(n);
            }

            if !wait {
                return Ok(0);
            }

            this.have_data.wait_for_completion_killable()?;
        }
    }
}

fn vq_callback(vq: &VirtQueue) {
    pr_info!("rust_virtio_rng: callback\n");

    let dev = vq.dev();

    let data =
        match dev
            .as_ref()
            .drvdata::<VirtioRngDriver>()
        {
            Ok(data) => data,
            Err(_) => return,
        };

    let len = match vq.get_buf() {
        Ok(Some((_token, len))) => len,

        Ok(None) => return,

        Err(e) => {
            pr_err!(
                "rust_virtio_rng: get_buf failed: {e:?}\n"
            );
            return;
        }
    };

    let len = len.min(DATA_SIZE as u32);

    data.data_avail.store(
        len,
        Ordering::Release,
    );

    pr_info!(
        "rust_virtio_rng: received {} bytes\n",
        len,
    );

    data.have_data.complete();
}