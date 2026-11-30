use std::time::Instant;
fn main() {
    let t = Instant::now();
    let mut x = 0.0f64;
    for i in 0..5_000_000u32 { x += (i as f64).sqrt() * 1.000001; }
    let nan = f64::NAN;
    println!("hello from Rust on {}: sum {:.1}, nan bits {:#x}, {:?}",
             std::env::consts::ARCH, x, nan.to_bits(), t.elapsed());
    let h: Vec<_> = (0..4).map(|n| std::thread::spawn(move || n * n)).collect();
    println!("threads: {:?}", h.into_iter().map(|j| j.join().unwrap()).collect::<Vec<_>>());
}
