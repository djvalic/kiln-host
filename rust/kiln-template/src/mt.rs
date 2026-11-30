//! CPython's random module as the |random filter uses it: MT19937
//! (Modules/_randommodule.c), random.seed(int) (init_by_array of the
//! int's 32-bit words) and Random.choice (_randbelow_with_getrandbits).

pub struct Mt {
    state: [u32; 624],
    index: usize,
}

impl Mt {
    fn init_genrand(s: u32) -> Mt {
        let mut mt = [0u32; 624];
        mt[0] = s;
        for i in 1..624 {
            mt[i] = 1812433253u32.wrapping_mul(mt[i - 1] ^ (mt[i - 1] >> 30)).wrapping_add(i as u32);
        }
        Mt { state: mt, index: 624 }
    }

    /// random.seed(n) for an int n
    pub fn seed(n: u64) -> Mt {
        let mut key: Vec<u32> = Vec::new();
        let mut v = n;
        while v > 0 {
            key.push(v as u32);
            v >>= 32;
        }
        if key.is_empty() {
            key.push(0);
        }
        let mut m = Mt::init_genrand(19650218);
        let mt = &mut m.state;
        let (mut i, mut j) = (1usize, 0usize);
        let mut k = 624.max(key.len());
        while k > 0 {
            mt[i] = (mt[i] ^ (mt[i - 1] ^ (mt[i - 1] >> 30)).wrapping_mul(1664525))
                .wrapping_add(key[j])
                .wrapping_add(j as u32);
            i += 1;
            j += 1;
            if i >= 624 {
                mt[0] = mt[623];
                i = 1;
            }
            if j >= key.len() {
                j = 0;
            }
            k -= 1;
        }
        k = 623;
        while k > 0 {
            mt[i] = (mt[i] ^ (mt[i - 1] ^ (mt[i - 1] >> 30)).wrapping_mul(1566083941)).wrapping_sub(i as u32);
            i += 1;
            if i >= 624 {
                mt[0] = mt[623];
                i = 1;
            }
            k -= 1;
        }
        mt[0] = 0x80000000;
        m
    }

    /// genrand_uint32
    pub fn next_u32(&mut self) -> u32 {
        const UPPER: u32 = 0x80000000;
        const LOWER: u32 = 0x7fffffff;
        const MAG: [u32; 2] = [0, 0x9908b0df];
        if self.index >= 624 {
            let mt = &mut self.state;
            for kk in 0..624 {
                let y = (mt[kk] & UPPER) | (mt[(kk + 1) % 624] & LOWER);
                mt[kk] = mt[(kk + 397) % 624] ^ (y >> 1) ^ MAG[(y & 1) as usize];
            }
            self.index = 0;
        }
        let mut y = self.state[self.index];
        self.index += 1;
        y ^= y >> 11;
        y ^= (y << 7) & 0x9d2c5680;
        y ^= (y << 15) & 0xefc60000;
        y ^= y >> 18;
        y
    }

    /// getrandbits(k), k <= 64
    fn getrandbits(&mut self, k: u32) -> u64 {
        if k <= 32 {
            return (self.next_u32() >> (32 - k)) as u64;
        }
        // words from least significant, the last one shifted
        let lo = self.next_u32() as u64;
        let hi = (self.next_u32() >> (64 - k)) as u64;
        lo | (hi << 32)
    }

    /// Random._randbelow_with_getrandbits(n), n > 0
    pub fn randbelow(&mut self, n: u64) -> u64 {
        let k = 64 - n.leading_zeros();
        let mut r = self.getrandbits(k);
        while r >= n {
            r = self.getrandbits(k);
        }
        r
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cpython_seed0() {
        // python3 -c "import random; random.seed(0); print([random.getrandbits(32) for _ in range(3)])"
        let mut m = Mt::seed(0);
        assert_eq!([m.next_u32(), m.next_u32(), m.next_u32()], [3626764237, 1654615998, 3255389356]);
        // random.seed(0); [random.choice(range(100)) for _ in range(5)]
        let mut m = Mt::seed(0);
        let v: Vec<u64> = (0..5).map(|_| m.randbelow(100)).collect();
        assert_eq!(v, vec![49, 97, 53, 5, 33]);
    }
}
