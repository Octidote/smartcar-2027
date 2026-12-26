/* Hypothetical 12 MHz trigger, host synthesis only. Stagger intervals
 * 120..149 and 420..449 last 81 and 79 ticks respectively, all others 80.
 * Sweep repeats 37 x 82, one 80, 37 x 78 ticks. Both clocks cover
 * 48000 ticks in 600 scans including the last interval. */
static inline unsigned scan_shift(unsigned i)
{
#ifdef TEST_SWEEP_CLOCK
    /* Two identical triangles per millisecond. */
    const unsigned j = i % 75u;
    return (j<38u ? j : 75u-j)*2u;
#else
    return i < 120 ? 0 : i < 150 ? i-120 : i < 420 ? 30 : i < 450 ? 450-i : 0;
#endif
}
