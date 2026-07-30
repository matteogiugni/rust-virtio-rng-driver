// SPDX-License-Identifier: GPL-2.0

//! Rust virtio RNG driver.
//!
//! Equivalent to `drivers/char/hw_random/virtio-rng.c`.

use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use core::cell::UnsafeCell;

use kernel::{
    device::Bound,
    hwrng::{HwRng, HwRngOptions, HwRngRegistration},
    prelude::*,
    sync::Completion,
    virtio::{
        self,
        virtqueue::{Virtqueue, VirtqueueInfo, Virtqueues},
    },
    device::Core,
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
    data: KBox<[u8; DATA_SIZE]>,
    data_avail: AtomicU32,
    data_idx: AtomicU32,
    removed: AtomicBool,
}

#[pinned_drop]
impl PinnedDrop for VirtioRngDriver {
    fn drop(self: Pin<&mut Self>) {
        // hwrng is automatically unregistered when dropped.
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
            data <- KBox::new([0; DATA_SIZE], GFP_KERNEL)?,
        })
    }

    fn init(&self, _vdev: &virtio::Device<Bound>) -> Result {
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
                if let Err(e) = this.get_ref().request_entropy() {
                    pr_err!("rust_virtio_rng: request_entropy failed: {e:?}\n");
                }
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
    fn vq(&self) -> &Virtqueue {
        // SAFETY: find_vqs returned at least one virtqueue.
        unsafe { self.vqs[0].as_ref() }
    }

    /// Submit a buffer to the virtqueue to receive random bytes.
    fn request_entropy(&self) -> Result {
        pr_info!("rust_virtio_rng: request_entropy\n");

        self.have_data.reinit();
        self.data_idx.store(0, Ordering::Release);

        // SAFETY: `data` buffer lives in the struct and remains valid
        // until get_buf returns it. We use self as token.
        let buf_ptr = self.data.as_ptr() as *mut u8;
        let ret = unsafe {
            self.vq().add_inbuf(
                buf_ptr,
                DATA_SIZE,
                self as *const Self as *mut core::ffi::c_void,
                GFP_KERNEL,
            )
        };
        pr_info!("rust_virtio_rng: after add_inbuf ret={:?}\n", ret);
        ret?;
        self.vq().kick();
        pr_info!("rust_virtio_rng: request_entropy completed + device kicked\n");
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

        let src = &self.data[idx as usize..idx as usize + n];
        buf[..n].copy_from_slice(src);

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

unsafe extern "C" fn vq_callback(vq: *mut kernel::bindings::virtqueue) {
    pr_info!("rust_virtio_rng: callback\n");
    // SAFETY: `vq` is provided by the virtio bus and is valid for the
    // duration of this callback.
    let vq = unsafe { Virtqueue::from_raw(vq) };

    let dev: &virtio::Device<Bound> = match vq.dev() {
        Ok(dev) => dev,
        Err(_) => return,
    };

    let data = match dev.as_ref().drvdata::<VirtioRngDriver>() {
        Ok(data) => data,
        Err(_) => return,
    };

    // Get the buffer back from the virtqueue and store the length.
    if let Some((_, len)) = vq.get_buf() {
        let len = len.min(DATA_SIZE as u32);

        data.data_avail.store(len, Ordering::Release);

        pr_info!("virtio_rng: received {} bytes\n", len);
        for i in 0..len as usize {
            pr_info!("byte[{}] = {:02x}\n", i, data.data[i]);
        }

        data.have_data.complete();
    }
}