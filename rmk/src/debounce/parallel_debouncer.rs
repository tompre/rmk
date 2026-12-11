//! Bit-sliced debouncer from the `fast-matrix` branch (27 Mar 2026), ported for the scan-rate test build. Each `u32`
//! word debounces 32 keys at once with a counter of `COUNTER_BITS` bit planes; a key changes once its counter reaches
//! `COUNTER_MAX` (pressed) or 0 (released). It counts scans, not milliseconds.

pub struct DebounceEvent<const N: usize> {
    hit_zero: [u32; N],
    hit_max: [u32; N],
    pub no_key_active: bool,
}

impl<const N: usize> DebounceEvent<N> {
    pub fn get_event_iter(self) -> DebounceIterator<N> {
        DebounceIterator {
            event: self,
            counter: 0,
        }
    }
}

impl<const N: usize> Default for DebounceEvent<N> {
    // todo: add check for size vs pins
    fn default() -> Self {
        Self {
            hit_max: [0; N],
            hit_zero: [0; N],
            no_key_active: true,
        }
    }
}

pub struct DebounceIterator<const N: usize> {
    event: DebounceEvent<N>,
    counter: usize,
}

impl<const N: usize> Iterator for DebounceIterator<N> {
    type Item = (usize, bool);

    #[inline]
    fn next(&mut self) -> Option<Self::Item> {
        for slot in 0..N {
            if self.event.hit_max[slot] != 0 {
                let i = self.event.hit_max[slot].ilog2() as usize;
                self.event.hit_max[slot] ^= 1 << i;

                return Some((i + slot * u32::BITS as usize, true));
            } else if self.event.hit_zero[slot] != 0 {
                let i = self.event.hit_zero[slot].ilog2() as usize;
                self.event.hit_zero[slot] ^= 1 << i;

                return Some((i + slot * u32::BITS as usize, false));
            }
        }
        None
    }
}

#[derive(Debug)]
#[allow(non_upper_case_globals)]
pub struct ParallelDebouncer<const Size: usize, const CounterBits: usize, const CounterMax: usize> {
    // todo: add const check for CounterMax < 2^CounterBits
    counters: [[u32; Size]; CounterBits],
    is_max: [u32; Size],
    is_zero: [u32; Size],
}

#[allow(non_upper_case_globals)]
impl<const N: usize, const CounterBits: usize, const CounterMax: usize> ParallelDebouncer<N, CounterBits, CounterMax> {
    const CAPACITY_CHECK: () = if CounterMax.ilog2() + 1 != CounterBits as u32 {
        panic!("Set the right number for CounterBits for CounterMax in ParallelDebouncer");
    };

    pub fn new() -> Self {
        let _ = Self::CAPACITY_CHECK;
        Self {
            counters: [[0; N]; CounterBits],
            is_max: [0; N],
            is_zero: [!0; N],
        }
    }

    #[inline]
    pub fn debounce(&mut self, raw_in: [u32; N]) -> DebounceEvent<N> {
        let mut event = DebounceEvent::<N>::default();
        for (i, raw_in) in raw_in.iter().copied().enumerate() {
            // read the cached bounds from the previous tick
            let old_is_max = self.is_max[i];
            let old_is_zero = self.is_zero[i];

            // determine which counters are saturtated and should not change
            let saturated_mask = (old_is_max & raw_in) | (old_is_zero & !raw_in);
            let active_mask = !saturated_mask;

            // bit-sliced carry/borrow calculation and state update
            let n = !raw_in;

            let mut p = self.counters[0][i] ^ n;

            self.counters[0][i] ^= active_mask;

            for b in 1..CounterBits {
                let next_p = (self.counters[b][i] ^ n) & p;
                self.counters[b][i] ^= p & active_mask;
                p = next_p;
            }

            // evaluate new bounds for the updated state
            let mut new_is_max = u32::MAX;
            let mut new_is_zero = u32::MAX;
            for b in 0..CounterBits {
                if (CounterMax & (1 << b)) != 0 {
                    new_is_max &= self.counters[b][i];
                } else {
                    new_is_max &= !self.counters[b][i];
                }
                new_is_zero &= !self.counters[b][i];
            }

            // cache the new bounds for the next tick
            self.is_max[i] = new_is_max;
            self.is_zero[i] = new_is_zero;

            event.hit_zero[i] = new_is_zero & !old_is_zero;
            event.hit_max[i] = new_is_max & !old_is_max;
            event.no_key_active &= new_is_zero == u32::MAX;
        }

        event
    }
}

#[cfg(test)]
mod test {

    #[test]
    fn test_counter() {
        use crate::debounce::parallel_debouncer::ParallelDebouncer;
        let one = [1u32];
        let zero = [0u32];
        let mut debounce = ParallelDebouncer::<1, 3, 5>::new();


        let u1 = debounce.debounce(one);
        let u2 = debounce.debounce(one);
        let u3 = debounce.debounce(one);
        let u4 = debounce.debounce(one);
        let u5 = debounce.debounce(one);

        assert!(
            [u1, u2, u3, u4]
                .iter()
                .all(|u| u.hit_max[0].count_ones() == 0 && u.hit_zero[0].count_ones() == 0)
        );
        assert_eq!(u5.hit_max[0].count_ones(), 1);

        let u5 = debounce.debounce(one);
        let u5_1 = debounce.debounce(one);
        let u4 = debounce.debounce(zero);
        let u3 = debounce.debounce(zero);
        let u2 = debounce.debounce(zero);
        let u1 = debounce.debounce(zero);
        let u0 = debounce.debounce(zero);

        assert!(
            [u1, u2, u3, u4, u5, u5_1]
                .iter()
                .all(|u| u.hit_max[0].count_ones() == 0 && u.hit_zero[0].count_ones() == 0)
        );
        assert_eq!(u0.hit_zero[0].count_ones(), 1);

        let u1 = debounce.debounce(one);
        let u2 = debounce.debounce(one);
        let u1_1 = debounce.debounce(zero);
        let u0 = debounce.debounce(zero);
        assert!([u1, u2, u1_1].iter().all(|u| u.hit_zero[0].count_ones() == 0));
        assert_eq!(u0.hit_zero[0].count_ones(), 1);
    }

    #[test]
    fn test_iter() {
        use super::DebounceEvent;
        let event = DebounceEvent {
            hit_max: [1 << 5; 1],
            hit_zero: [1 << 6; 1],
            no_key_active: false,
        };

        let mut it = event.get_event_iter();
        assert_eq!(it.next(), Some((5usize, true)));
        assert_eq!(it.next(), Some((6usize, false)));
        assert_eq!(it.next(), None);

        let event = DebounceEvent {
            hit_max: [1 << 5; 2],
            hit_zero: [1 << 6; 2],
            no_key_active: false,
        };

        let mut it = event.get_event_iter();
        assert_eq!(it.next(), Some((5usize, true)));
        assert_eq!(it.next(), Some((6usize, false)));
        assert_eq!(it.next(), Some((37usize, true)));
        assert_eq!(it.next(), Some((38usize, false)));
        assert_eq!(it.next(), None);
    }
}
