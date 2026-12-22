//! extras/adxl345.py's AccelQueryHelper (stage 7 accelerometer): the
//! client a measurement collects batches in, its sample filter and
//! write_to_file. (AccelCommandHelper's commands are in lis2dw.rs, the
//! only accelerometer that uses it here.)

use std::rc::Rc;
use std::sync::Mutex;
use std::thread::JoinHandle;

use kiln_motion::py;

use super::bulk_sensor::Batch;

/// adxl345.AccelQueryHelper
pub struct AccelQuery {
    pub is_finished: bool,
    pub request_start_time: f64,
    pub request_end_time: f64,
    pub msgs: Vec<Rc<Batch>>,
    pub samples: Vec<[f64; 4]>,
}

impl AccelQuery {
    // AccelQueryHelper.__init__ (print_time: toolhead.get_last_move_time())
    pub fn new(print_time: f64) -> AccelQuery {
        AccelQuery { is_finished: false, request_start_time: print_time, request_end_time: print_time, msgs: Vec::new(), samples: Vec::new() }
    }

    // AccelQueryHelper.handle_batch
    pub fn handle_batch(&mut self, msg: &Rc<Batch>) -> bool {
        if self.is_finished {
            return false;
        }
        if self.msgs.len() >= 10000 {
            // Avoid filling up memory with too many samples
            return false;
        }
        self.msgs.push(msg.clone());
        true
    }

    // AccelQueryHelper.has_valid_samples
    pub fn has_valid_samples(&self) -> bool {
        self.msgs.iter().any(|m| {
            let first_sample_time = m.data[0][0];
            let last_sample_time = m.data[m.data.len() - 1][0];
            !(first_sample_time > self.request_end_time || last_sample_time < self.request_start_time)
        })
    }

    // AccelQueryHelper.get_samples
    pub fn get_samples(&mut self) -> &[[f64; 4]] {
        if self.msgs.is_empty() {
            return &self.samples;
        }
        let total: usize = self.msgs.iter().map(|m| m.data.len()).sum();
        let mut samples = Vec::with_capacity(total);
        for msg in &self.msgs {
            for s in &msg.data {
                if s[0] < self.request_start_time {
                    continue;
                }
                if s[0] > self.request_end_time {
                    break;
                }
                samples.push(*s);
            }
        }
        self.samples = samples;
        &self.samples
    }

    /// write_to_file's `self.samples or self.get_samples()`
    pub fn file_samples(&mut self) -> Vec<[f64; 4]> {
        if self.samples.is_empty() {
            self.get_samples();
        }
        self.samples.clone()
    }
}

/// The raw data file's text ("%.6f" columns)
pub fn raw_csv(samples: &[[f64; 4]]) -> String {
    let mut out = String::with_capacity(samples.len() * 48 + 32);
    out.push_str("#time,accel_x,accel_y,accel_z\n");
    for s in samples {
        for (k, v) in s.iter().enumerate() {
            if k > 0 {
                out.push(',');
            }
            out.push_str(&py::fmt_f(*v, 6));
        }
        out.push('\n');
    }
    out
}

/// The files being written (write_to_file's processes)
static WRITERS: Mutex<Vec<JoinHandle<()>>> = Mutex::new(Vec::new());

/// AccelQueryHelper.write_to_file: klippy writes from a child process at
/// nice 20 (the reactor doesn't wait); here a thread at the lowest
/// priority. Errors are the child's (not reported).
pub fn write_to_file(filename: String, samples: Vec<[f64; 4]>) {
    let h = std::thread::spawn(move || {
        // os.nice(20) (a thread's own priority on Linux)
        // SAFETY: plain syscalls on the calling thread
        unsafe {
            let tid = libc::syscall(libc::SYS_gettid) as libc::id_t;
            libc::setpriority(libc::PRIO_PROCESS, tid, 19);
        }
        let _ = std::fs::write(&filename, raw_csv(&samples));
    });
    let mut w = WRITERS.lock().unwrap();
    w.retain(|j| !j.is_finished());
    w.push(h);
}

/// Wait for the files being written (the live replay's end, as its
/// harness joins klippy's child processes)
pub fn join_writers() {
    let hs: Vec<JoinHandle<()>> = std::mem::take(&mut *WRITERS.lock().unwrap());
    for h in hs {
        let _ = h.join();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn batch(t0: f64, n: usize) -> Rc<Batch> {
        Rc::new(Batch { data: (0..n).map(|k| [t0 + k as f64 * 0.1, k as f64, 0., 1.]).collect(), errors: 0, overflows: 0 , raw: None })
    }

    // AccelQueryHelper: the window filter (a sample before the start is
    // skipped, the first after the end stops that message), the interval
    // test, finished clients
    #[test]
    fn query_helper() {
        let mut q = AccelQuery::new(1.05);
        assert!(q.handle_batch(&batch(1.0, 5)));
        assert!(q.handle_batch(&batch(2.0, 3)));
        q.request_end_time = 1.25;
        assert!(q.has_valid_samples());
        let s: Vec<f64> = q.get_samples().iter().map(|s| s[0]).collect();
        assert_eq!(s, vec![1.1, 1.2]);
        q.is_finished = true;
        assert!(!q.handle_batch(&batch(3.0, 1)));
        let mut q = AccelQuery::new(5.);
        q.handle_batch(&batch(1.0, 2));
        q.request_end_time = 6.;
        assert!(!q.has_valid_samples());
        assert!(q.get_samples().is_empty());
        assert_eq!(raw_csv(&[[1.5, -0.25, 2., 1e-7]]), "#time,accel_x,accel_y,accel_z\n1.500000,-0.250000,2.000000,0.000000\n");
    }
}
