//! Kiln patch 0001 (serialhdl.py, half-duplex RS-485 TDD, the AD5X's IFS
//! board): the poll timer's decision. The MCU answers each block it gets,
//! so when the bus was quiet both ways for 20 ms the host sends a
//! debug_nop to give the board its turn. `last_tx_time` is set on every
//! real send (Kiln's change: a keep-alive never follows a command too
//! soon), `last_rx_time` by the dispatch thread on every message.

/// TDD_INTERVAL: the poll period and the quiet time before a keep-alive
pub const TDD_INTERVAL: f64 = 0.020;

/// `_tdd_poll_event(eventtime)`: (send a debug_nop, next wake time).
/// `kick`: when set_clock_est last ran (klippy's
/// `update_timer(tdd_timer, monotonic() + 0.020)` from the dispatch
/// thread): a poll before kick + 0.020 does not send and wakes then.
pub fn poll(eventtime: f64, last_rx_time: f64, last_tx_time: f64, kick: Option<f64>) -> (bool, f64) {
    if let Some(k) = kick {
        let t = k + TDD_INTERVAL;
        if eventtime < t {
            return (false, t);
        }
    }
    let send = eventtime - last_rx_time >= TDD_INTERVAL && eventtime - last_tx_time >= TDD_INTERVAL;
    (send, eventtime + TDD_INTERVAL)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn quiet_bus_gets_a_keepalive() {
        // both quiet for 25 ms: send
        assert_eq!(poll(10.025, 10.0, 10.0, None), (true, 10.025 + 0.020));
        // 10.020 - 10.0 is 0.019999999999999574 in floats (as in Python):
        // not yet
        assert_eq!(poll(10.020, 10.0, 10.0, None).0, false);
        // a receive 19 ms ago: no
        assert_eq!(poll(10.020, 10.001, 9.0, None).0, false);
        // a send 5 ms ago (Kiln: every real send counts): no
        assert_eq!(poll(10.020, 9.0, 10.015, None).0, false);
        // never anything: send
        assert_eq!(poll(100., 0., 0., None).0, true);
    }

    #[test]
    fn clock_estimate_moves_the_timer() {
        // set_clock_est 10 ms before the poll: no send, wake 20 ms after it
        assert_eq!(poll(10.0, 0., 0., Some(9.99)), (false, 9.99 + 0.020));
        // an old kick (more than 20 ms ago) changes nothing
        assert_eq!(poll(10.0, 0., 0., Some(9.0)), (true, 10.020));
    }

    /// The sequence of a quiet board: one keep-alive every 20 ms; a
    /// command in between (last_tx_time) pushes the next one back
    #[test]
    fn keepalive_sequence() {
        let (mut rx, mut tx, mut t) = (0f64, 0f64, 1.0f64);
        let mut sent = Vec::new();
        for i in 0..6 {
            if i == 3 {
                // a real send 1 ms before this poll
                tx = t - 0.001;
            }
            let (s, next) = poll(t, rx, tx, None);
            if s {
                tx = t;
                sent.push(i);
                // the board's answer 2 ms later
                rx = t + 0.002;
            }
            t = next;
        }
        // poll 1: the answer of poll 0 came 18 ms before (no); 2: yes; 3:
        // a send 1 ms before; 4: the send 21 ms ago but the answer of poll
        // 2 is old: yes
        assert_eq!(sent, vec![0, 2, 4]);
    }
}
