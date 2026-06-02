/*
 * ArduinoNanoQrPulseGenerator.ino
 * ----------------------------------------------------
 * Quadrature encoder signal generator with serial console control
 *
 *      Target: Arduino Nano (ATmega328P, 16 MHz, 5V)
 *
 *          Outputs:
 *          - Quadrature A: D2
 *          - Quadrature B: D3
 *          - LED: D13 (LED_BUILTIN), toggled at each quadrature step when enabled
 *
 *          Serial console commands (115200 8N1):
 *              F<freq>   : set step frequency in Hz, e.g. F4000
 *              B<steps>  : Generate the specified number of quadrature steps and then stop
 *              D0        : set direction REVERSE
 *              D1        : set direction FORWARD
 *              E0        : E0 : disable pulses (hold last A/B state, LED off)
 *              E1        : enable pulses
 *              P         : run Profile <n>
 *              R         : reset counters to 0
 *              S         : show current status
 *              H         : show help
 *              Z         : Reboot Arduinob
 *
 *
 * **** WARNING: Arduino Nano I/O is 5V. Use proper level shifting to connect A/B to 3.3V STM32 pins. ****
 *
 *
 * Created by: Franco Pierazzoli
 * Last updated: 19/01/2026
 *
 * Version History
 * - V1.0 (27/11/2025): Firts Version
 * - V1.1 (03/12/2025): Added rev/s-based control, burst in revolutions, and extended status information for turbine emulation.
 * - V1.2 (07/01/2026): Ensured coherent quadrature outputs on stop/disable to prevent illegal transitions and spurious direction detection.
 * - V1.3 (16/01/2026): Add profile-based pulse generator to execute repeatable dynamic flow test
 * - V1.4 (19/01/2026): Add loop-capable profile execution and new dynamic test profiles
 * - V1.5 (19/01/2026): Add new Profiles.
 * - V1.6 (29/01/2026): Add new Profiles.
 * - V1.7 (03/02/2026): Add new Profiles.
 * - V1.8 (04/02/2026): Add Water Hammer Profiles.
 *
 *
 */



// Library Inclusion
#include <Arduino.h>
#include <avr/wdt.h>
#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/pgmspace.h>
#include "coloredPrintf.h"



// --- Pin Definitions for Arduino NANO ---
#define A_PIN        2   // Quadrature A output (PD2)
#define B_PIN        3   // Quadrature B output (PD3)



// Default step frequency in Hz (quadrature state updates per second)
#define DEFAULT_STEP_FREQUENCY   10UL

// Supported frequency range (step frequency)
#define MIN_STEP_FREQUENCY       1UL
#define MAX_STEP_FREQUENCY       20000UL

// Number of quadrature steps generated per turbine revolution
// With current LPTIM config (counting on falling edges only) we have:
//   LPTIM_counts = steps / 2
// If we want 4 LPTIM counts per revolution (ARR = 3 -> 4 ticks/rev),
// we must generate 8 steps per revolution.
#define STEPS_PER_REVOLUTION     8UL



// Quadrature states: [A,B]
static const uint8_t quad_states[4][2] = {
    {0, 0},  // state 0
    {0, 1},  // state 1
    {1, 1},  // state 2
    {1, 0}   // state 3
};



// Timer Management
uint16_t chosenOCR                = 0xFFFF;
uint8_t  chosenCS                 = 0;

uint32_t g_stepFrequency          = DEFAULT_STEP_FREQUENCY;

volatile uint8_t  g_quadIndex     = 0;
volatile bool     g_forward       = true;          // true = forward, false = reverse
volatile bool     g_enabled       = false;         // true = pulses active, false = outputs forced low

// Counters for verification
volatile uint32_t g_stepCounter   = 0;             // total number of steps generated (monotonic)
volatile int32_t  g_position      = 0;             // signed position (increments/decrements with direction)

// Burst Management
volatile uint32_t g_burstRemaining = 0;



// Profile Management
typedef enum
{
    SEG_BURST = 0,
    SEG_PAUSE = 1,
    SEG_LOOP  = 2,
    SEG_STEPS = 3,   // NEW: burst expressed in quadrature steps (not revolutions)
} seg_kind_t;


typedef struct
{
    seg_kind_t kind;
    bool forward;
    uint16_t rev_x100;     // e.g. 25 => 0.25 rev/s, 1000 => 10.00 rev/s
    uint16_t revs;         // SEG_BURST: revolutions, SEG_STEPS: steps
    uint32_t pause_ms;     // only for SEG_PAUSE / SEG_LOOP
} segment_t;

static bool g_profileActive = false;
static uint8_t g_segIndex = 0;
static uint32_t g_pauseDeadline = 0;

static const segment_t* g_profile = NULL;
static uint8_t g_profileLen = 0;
static bool g_segStarted = false;

// Loop state (single level, non-nested)
static bool    g_loopActive = false;
static uint8_t g_loopStartIndex = 0;
static uint16_t g_loopRemaining = 0;
static uint8_t g_loopEndIndex = 0;

// Suppress automatic status printing inside setupTimer1() (used by profiles)
static bool g_suppressStatusPrint = false;

// Loop progress info (for printing)
static uint16_t g_loopTotalIters = 0;   // total iterations requested by LOOP_TO()
static uint16_t g_loopIter = 0;         // current iteration number (1..total)



// Profile Start Macro
#define START_PROFILE(n)    StartProfile(profile_P##n, (uint8_t)(sizeof(profile_P##n) / sizeof(profile_P##n[0])))
#define LOOP_TO(startIdx, count)   { SEG_LOOP, true, 0, (uint16_t)(count), (uint32_t)(startIdx) }

// Profiles Definition
static const segment_t profile_P1[] PROGMEM =
{   // kind         forward    rev_x100     revs        pause_ms       Phase    Duration in secs (100*revs/rev_x100)
    { SEG_BURST,    true,            25,      5,               0 }, // 1        20
    { SEG_PAUSE,    true,             0,      0,            2000 }, // 2        2
    { SEG_BURST,    true,          2000,    200,               0 }, // 3        10
    { SEG_PAUSE,    true,             0,      0,            2000 }, // 4        2
    { SEG_BURST,    true,            25,      5,               0 }, // 5        20
    { SEG_PAUSE,    true,             0,      0,            2000 }, // 6        2
};

static const segment_t profile_P2[] PROGMEM =
{   // kind         forward    rev_x100     revs        pause_ms       Phase    Duration in secs (100*revs/rev_x100)
    { SEG_BURST,    true,          2000,    200,               0 }, // 1        10
    { SEG_PAUSE,    true,             0,      0,            2000 }, // 2        2
    { SEG_BURST,    true,            25,      5,               0 }, // 3        20
    { SEG_PAUSE,    true,             0,      0,            2000 }, // 4        2
    { SEG_BURST,    true,          2000,    200,               0 }, // 5        10
    { SEG_PAUSE,    true,             0,      0,            2000 }, // 6        2
};

static const segment_t profile_P3[] PROGMEM =
{   // kind         forward    rev_x100     revs        pause_ms       Phase    Duration in secs (100*revs/rev_x100)
    { SEG_BURST,    true,          2000,    200,               0 }, // 1        10
    { SEG_BURST,    true,          1000,    100,               0 }, // 2        10
    { SEG_BURST,    true,           500,     50,               0 }, // 3        10
    { SEG_BURST,    true,           250,     25,               0 }, // 4        10
    { SEG_BURST,    true,           500,     50,               0 }, // 5        10
    { SEG_BURST,    true,          1000,    100,               0 }, // 6        10
    { SEG_BURST,    true,          2000,    200,               0 }, // 7        10
};

// 40 cycles around ~700 L/h region (stress interpolation/bin selection)
// each cycle: 10 rev @ 6.0 rps  + 10 rev @ 7.5 rps
// total revs = 40 * 20 = 800 rev
static const segment_t profile_P4[] PROGMEM =
{
    // kind         forward    rev_x100     revs        pause_ms       Phase    Duration in secs (100*revs/rev_x100)
    { SEG_BURST,    true,           600,     10,               0 }, // 1        1,67
    { SEG_BURST,    true,           750,     10,               0 }, // 2        1,33

    // Repeat the 2 segments above 40 times total
    LOOP_TO(0, 40)
};

static const segment_t profile_P5[] PROGMEM =
{
    // kind         forward    rev_x100     revs        pause_ms       Phase    Duration in secs (100*revs/rev_x100)
    { SEG_BURST,    true,           600,     10,               0 }, // 1        1,67
    { SEG_PAUSE,    true,             0,      0,            3000 }, // 2        3
    { SEG_BURST,    true,           750,     10,               0 }, // 3        1,33
    { SEG_PAUSE,    true,             0,      0,            3000 }, // 4        3

    // Repeat the 4 segments above 40 times total
    LOOP_TO(0, 40)
};

// Like P4 but with the direction reversed
static const segment_t profile_P6[] PROGMEM =
{
    // kind         forward    rev_x100     revs        pause_ms       Phase    Duration in secs (100*revs/rev_x100)
    { SEG_BURST,    false,          600,     10,               0 }, // 1        1,67
    { SEG_BURST,    false,          750,     10,               0 }, // 2        1,33

    // Repeat the 2 segments above 40 times total
    LOOP_TO(0, 40)
};

// Like P5 but with the direction reversed
static const segment_t profile_P7[] PROGMEM =
{
    // kind         forward    rev_x100     revs        pause_ms       Phase    Duration in secs (100*revs/rev_x100)
    { SEG_BURST,    false,          600,     10,               0 }, // 1        1,67
    { SEG_PAUSE,    false,            0,      0,            3000 }, // 2        3
    { SEG_BURST,    false,          750,     10,               0 }, // 3        1,33
    { SEG_PAUSE,    false,            0,      0,            3000 }, // 4        3

    // Repeat the 4 segments above 40 times total
    LOOP_TO(0, 40)
};

// each cycle: 92 rev @ 10.0 rps  + 8 rev @ 1.0 rps
static const segment_t profile_P8[] PROGMEM =
{
    // kind         forward    rev_x100     revs        pause_ms       Phase    Duration in secs (100*revs/rev_x100)
    { SEG_BURST,    true,          1000,     92,               0 }, // 1        9,2
    { SEG_BURST,    true,           100,      8,               0 }, // 2        8
};

// Like P5 but longer pause
static const segment_t profile_P9[] PROGMEM =
{
    // kind         forward    rev_x100     revs        pause_ms       Phase    Duration in secs (100*revs/rev_x100)
    { SEG_BURST,    true,           600,     10,               0 }, // 1        1,67
    { SEG_PAUSE,    true,             0,      0,            5000 }, // 2        5
    { SEG_BURST,    true,           750,     10,               0 }, // 3        1,33
    { SEG_PAUSE,    true,             0,      0,            5000 }, // 4        5

    // Repeat the 4 segments above 40 times total
    LOOP_TO(0, 40)
};

static const segment_t profile_P10[] PROGMEM =
{
    // kind         forward    rev_x100     revs        pause_ms       Phase    Duration in secs (100*revs/rev_x100)
    { SEG_BURST,    true,          1000,     80,               0 }, // 1        8
    { SEG_BURST,    true,           500,     40,               0 }, // 2        8
    { SEG_BURST,    true,           200,     20,               0 }, // 3        10
    { SEG_BURST,    true,           100,     20,               0 }, // 4        20
    { SEG_BURST,    true,            50,     20,               0 }, // 5        40

    // Repeat the 5 segments above 3 times total
    LOOP_TO(0, 3)
};

static const segment_t profile_P11[] PROGMEM =
{
    // Warm-up: 30 rev @ 1 rps
    { SEG_BURST, true,  100, 30, 0 },   // 30s

    // --- 20 revolutions @ ~1 rev / 2s ---
    { SEG_BURST, true, 1000,  1, 0 },   // ~0.1s
    { SEG_PAUSE, true,    0,  0, 1900 },// 1.9s  -> total ~2.0s
    LOOP_TO(1, 20),

    // --- 20 revolutions @ ~1 rev / 3s ---
    { SEG_BURST, true, 1000,  1, 0 },
    { SEG_PAUSE, true,    0,  0, 2900 },
    LOOP_TO(4, 20),

    // --- 20 revolutions @ ~1 rev / 4s ---
    { SEG_BURST, true, 1000,  1, 0 },
    { SEG_PAUSE, true,    0,  0, 3900 },
    LOOP_TO(7, 20),

    // --- 20 revolutions @ ~1 rev / 5s ---
    { SEG_BURST, true, 1000,  1, 0 },
    { SEG_PAUSE, true,    0,  0, 4900 },
    LOOP_TO(10, 20),
};

static const segment_t profile_P12[] PROGMEM =
{
    { SEG_BURST, true, 500,  50, 0 },    // 50 rev @ 5 rps  -> 10s
    { SEG_PAUSE, true,   0,   0, 20000 },// stop 20s
    { SEG_BURST, true, 500,  50, 0 },    // 10s
    { SEG_PAUSE, true,   0,   0, 60000 },// stop 60s
    { SEG_BURST, true, 500,  50, 0 },    // 10s
};

static const segment_t profile_P13[] PROGMEM =
{
    { SEG_BURST, true, 800, 2, 0 },      // 2 rev @ 8 rps -> 0.25s
    { SEG_PAUSE, true,   0, 0, 500 },    // 0.5s
    LOOP_TO(0, 100),
};

// Like P13 but longer pause
static const segment_t profile_P14[] PROGMEM =
{
    { SEG_BURST, true, 800, 2, 0 },      // 2 rev @ 8 rps -> 0.25s
    { SEG_PAUSE, true,   0, 0, 1200 },   // 1.2s
    LOOP_TO(0, 100),
};

static const segment_t profile_P15[] PROGMEM =
{
    // Warm-up: 40 rev @ 8 rps (stable high-flow reference)
    { SEG_BURST, true, 800, 40, 0 },

    // 20x: 1 rev @ 0.5 rps then pause 1.5s  -> ~2.0s/rev => ~0.5 rps effective
    { SEG_BURST, true, 50, 1, 0 },
    { SEG_PAUSE, true, 0,  0, 1500 },
    LOOP_TO(1, 20),

    // 20x: 1 rev @ 0.5 rps then pause 2.0s  -> ~3.0s/rev => ~0.33 rps effective
    { SEG_BURST, true, 50, 1, 0 },
    { SEG_PAUSE, true, 0,  0, 2000 },
    LOOP_TO(4, 20),

    // 20x: 1 rev @ 0.5 rps then pause 2.5s  -> ~4.0s/rev => ~0.25 rps effective
    { SEG_BURST, true, 50, 1, 0 },
    { SEG_PAUSE, true, 0,  0, 2500 },
    LOOP_TO(7, 20),

    // 20x: 1 rev @ 0.5 rps then pause 3.0s  -> ~5.0s/rev => ~0.20 rps effective
    { SEG_BURST, true, 50, 1, 0 },
    { SEG_PAUSE, true, 0,  0, 3000 },
    LOOP_TO(10, 20),

    // Continuous reference: 50 rev @ 0.5 rps (no pause)
    { SEG_BURST, true, 50, 50, 0 },
};

static const segment_t profile_P16[] PROGMEM =
{
    // A) Stable forward flow (e.g. 8 rps for 40 rev -> 5 s)
    { SEG_BURST, true, 800, 40, 0 },

    // B) Fast deceleration to zero (coarse but effective)
    { SEG_BURST, true, 400, 10, 0 },   // 4 rps
    { SEG_BURST, true, 200,  6, 0 },   // 2 rps
    { SEG_BURST, true, 100,  4, 0 },   // 1 rps
    { SEG_BURST, true,  50,  2, 0 },   // 0.5 rps

    // Short stop before rebound (water hammer delay)
    { SEG_PAUSE, true,   0,  0, 150 }, // 150 ms

    // C) Rebound: brief reverse (under 1 rev) -> requires SEG_STEPS
    { SEG_STEPS, false, 600,  2, 0 },  // REV: 2 steps  (~1/4 rev) @ 6 rps
    { SEG_PAUSE, true,    0,  0,  80 },

    // D) Ring-down: damped oscillation
    { SEG_STEPS, true,  400,  1, 0 },  // FWD 1 step
    { SEG_PAUSE, true,    0,  0, 120 },

    { SEG_STEPS, false, 300,  1, 0 },  // REV 1 step
    { SEG_PAUSE, true,    0,  0, 200 },

    { SEG_STEPS, true,  200,  1, 0 },  // FWD 1 step
    { SEG_PAUSE, true,    0,  0, 400 },

    // E) Final stop
    { SEG_PAUSE, true,    0,  0, 5000 },
};

static const segment_t profile_P17[] PROGMEM =
{
    // ------------------------------------------------------------
    // Phase 1: Forward steady flow (batch active)
    // 8 rps, 32 rev  -> batching sicuramente attivo
    // ------------------------------------------------------------
    { SEG_BURST, true, 800, 32, 0 },

    // ------------------------------------------------------------
    // Phase 2: Abrupt stop (valve slam)
    // Very short pause: no deceleration
    // ------------------------------------------------------------
    { SEG_PAUSE, true, 0, 0, 120 },   // ~120 ms stop

    // ------------------------------------------------------------
    // Phase 3: Water hammer rebound (micro reverse)
    // Very short, < 1 rev total
    // ------------------------------------------------------------
    { SEG_STEPS, false, 600, 3, 0 },  // 3 steps reverse @ 6 rps
    { SEG_PAUSE, true,  0,   0, 60 },

    // ------------------------------------------------------------
    // Phase 4: Damped oscillation
    // ------------------------------------------------------------
    { SEG_STEPS, true,  400, 1, 0 },  // +1 step
    { SEG_PAUSE, true,  0,   0, 80 },
    { SEG_STEPS, false, 300, 1, 0 },  // -1 step
    { SEG_PAUSE, true,  0,   0, 120 },

    // ------------------------------------------------------------
    // Phase 5: Flow resumes slowly (new physical regime)
    // IMPORTANT: should NOT be merged with previous batch
    // ------------------------------------------------------------
    { SEG_BURST, true, 100, 4, 0 },   // 1 rps, 4 rev

    // ------------------------------------------------------------
    // Phase 6: Normal forward flow again
    // ------------------------------------------------------------
    { SEG_BURST, true, 600, 16, 0 },  // 6 rps, 16 rev

    // ------------------------------------------------------------
    // End
    // ------------------------------------------------------------
    { SEG_PAUSE, true, 0, 0, 3000 },
};






// Writes the current quadrature state to the output pins.
// Keeps outputs coherent with g_quadIndex.
static inline void ApplyQuadOutputs()
{
    //digitalWrite(A_PIN, quad_states[g_quadIndex][0]);
    //digitalWrite(B_PIN, quad_states[g_quadIndex][1]);
    uint8_t a = quad_states[g_quadIndex][0];
    uint8_t b = quad_states[g_quadIndex][1];
    if (a) PORTD |=  (1 << PD2); else PORTD &= ~(1 << PD2);
    if (b) PORTD |=  (1 << PD3); else PORTD &= ~(1 << PD3);
}



static void enablePulses(bool enable)
{
    noInterrupts();

    if(enable)
    {
        g_enabled = true;
    }
    else
    {
        g_enabled = false;
    }

    ApplyQuadOutputs();
    interrupts();
}






// Timer1 compare match ISR: generates one quadrature step when enabled
ISR(TIMER1_COMPA_vect)
{
    if (!g_enabled)
    {
        // Keep last valid quadrature state on outputs (do NOT force 00)
        //ApplyQuadOutputs();
        return;
    }

    // Normal quadrature stepping...

    // Update quadrature index according to direction
    if (g_forward)
    {
        g_quadIndex = (g_quadIndex + 1) & 0x03; // 0..3
        g_position++;                           // signed position
    }
    else
    {
        g_quadIndex = (g_quadIndex + 3) & 0x03; // equivalent to -1 modulo 4
        g_position--;                           // signed position
    }

    g_stepCounter++; // total number of steps generated

    uint8_t a = quad_states[g_quadIndex][0];
    uint8_t b = quad_states[g_quadIndex][1];

    // Update A (D2 -> PD2)
    if (a)
        PORTD |=  (1 << PD2);
    else
        PORTD &= ~(1 << PD2);

    // Update B (D3 -> PD3)
    if (b)
        PORTD |=  (1 << PD3);
    else
        PORTD &= ~(1 << PD3);

    // Toggle LED on D13 (PB5) at each step
    PINB |= (1 << PB5); // writing 1 to PINx toggles the corresponding PORT bit on AVR

    // Burst Management
    if (g_burstRemaining > 0)
    {
        g_burstRemaining--;
        if (g_burstRemaining == 0)
        {
            g_enabled = false;

            // Do NOT force outputs low. Leave them at the last valid quadrature state.
            ApplyQuadOutputs(); // optional, but harmless
        }
    }
}






static uint32_t RevX100_ToStepHz(uint32_t rev_x100)
{
    uint64_t mul = (uint64_t)rev_x100 * (uint64_t)STEPS_PER_REVOLUTION;
    uint32_t stepHz = (uint32_t)((mul + 50ULL) / 100ULL);
    if (stepHz < MIN_STEP_FREQUENCY) stepHz = MIN_STEP_FREQUENCY;
    if (stepHz > MAX_STEP_FREQUENCY) stepHz = MAX_STEP_FREQUENCY;
    return stepHz;
}

static void StartBurst(bool forward, uint16_t rev_x100, uint16_t revs)
{
    uint32_t stepHz = RevX100_ToStepHz(rev_x100);

    // Reconfigure timer without printing partial status
    g_suppressStatusPrint = true;
    setupTimer1(stepHz);
    g_suppressStatusPrint = false;

    // Arm burst atomically
    cli();
    g_forward        = forward;
    g_burstRemaining = (uint32_t)revs * (uint32_t)STEPS_PER_REVOLUTION;
    g_enabled        = true;
    sei();

    // Now print a coherent status snapshot (Enabled=YES, counters aligned, etc.)
    printStatus();
}

static void PrintProfileSummary(const segment_t* p, uint8_t len)
{
    // ----------------------------
    // 1) Raw counts (do NOT expand)
    // ----------------------------
    uint16_t raw_bursts = 0;
    uint16_t raw_pauses = 0;
    uint16_t raw_loops  = 0;

    for (uint8_t k = 0; k < len; k++)
    {
        segment_t seg;
        memcpy_P(&seg, (const void*)(p + k), sizeof(segment_t));

        if      (seg.kind == SEG_BURST) raw_bursts++;
        else if (seg.kind == SEG_PAUSE) raw_pauses++;
        else if (seg.kind == SEG_LOOP)  raw_loops++;
        else if (seg.kind == SEG_STEPS) raw_bursts++;
    }

    // -----------------------------------------
    // 2) Expanded totals (simulate execution)
    //    Supports single LOOP_TO per profile.
    // -----------------------------------------
    uint64_t total_ms   = 0;
    uint64_t total_revs = 0;
    uint64_t total_steps = 0;   // total quadrature steps (bursts + step-bursts)

    bool     loopActive    = false;
    uint8_t  loopStart     = 0;
    uint8_t  loopEnd       = 0;
    uint16_t loopRemaining = 0;   // remaining repeats after first pass

    uint8_t i = 0;
    uint32_t guard = 0;

    while (i < len)
    {
        if (++guard > 5000UL)
        {
            PRINT_TO_CONSOLE_RED("ERROR: profile summary expansion overflow. Check loops.\r\n");
            break;
        }

        segment_t seg;
        memcpy_P(&seg, (const void*)(p + i), sizeof(segment_t));

        if (seg.kind == SEG_LOOP)
        {
            uint8_t  startIdx = (uint8_t)(seg.pause_ms & 0xFF);
            uint16_t count    = seg.revs;

            // Basic validation
            if (count == 0 || startIdx >= len || startIdx >= i)
            {
                PRINT_TO_CONSOLE_RED("ERROR: profile summary: invalid SEG_LOOP (start=%u,count=%u)\r\n",
                                     (unsigned)startIdx, (unsigned)count);
                break;
            }

            if (!loopActive)
            {
                // First time we encounter the loop directive
                loopActive    = true;
                loopStart     = startIdx;
                loopEnd       = i;

                // Body already executed once before reaching SEG_LOOP
                loopRemaining = (count > 0) ? (uint16_t)(count - 1) : 0;
            }
            else
            {
                // We are allowed to re-encounter the SAME loop directive many times
                // (this happens after each jump-back).
                // Any other SEG_LOOP would be nested/multiple and is NOT supported.
                if (i != loopEnd || startIdx != loopStart)
                {
                    PRINT_TO_CONSOLE_RED("ERROR: profile summary: nested/multiple SEG_LOOP not supported.\r\n");
                    break;
                }
            }

            if (loopRemaining > 0)
            {
                loopRemaining--;
                i = loopStart;     // jump back to loop body
                continue;
            }
            else
            {
                // Loop finished, continue after SEG_LOOP
                loopActive = false;
                i++;
                continue;
            }
        }

        if (seg.kind == SEG_PAUSE)
        {
            total_ms += (uint64_t)seg.pause_ms;
            i++;

            continue;
        }

        if (seg.kind == SEG_BURST)
        {
            // Add duration from revs and rev_x100:
            // seconds = (100 * revs) / rev_x100
            if (seg.rev_x100 > 0)
            {
                uint64_t ms = 100ULL * (uint64_t)seg.revs * 1000ULL;
                ms /= (uint64_t)seg.rev_x100;
                total_ms += ms;
            }

            total_revs += (uint64_t)seg.revs;
            total_steps += (uint64_t)seg.revs * (uint64_t)STEPS_PER_REVOLUTION;
            i++;
            continue;
        }

        if (seg.kind == SEG_STEPS)
        {
            // NOTE: for SEG_STEPS we use seg.revs field as "steps"
            uint32_t stepHz = RevX100_ToStepHz(seg.rev_x100);

            if (stepHz > 0)
            {
                // duration_ms = steps / stepHz * 1000
                // rounded to nearest ms
                uint64_t ms = ((uint64_t)seg.revs * 1000ULL + (uint64_t)(stepHz / 2U)) / (uint64_t)stepHz;
                total_ms += ms;
            }

            total_steps += (uint64_t)seg.revs;

            // Also contribute to total_revs as integer part only (kept for backward compatibility)
            // (The accurate value will be printed from total_steps below.)
            total_revs += (uint64_t)seg.revs / (uint64_t)STEPS_PER_REVOLUTION;

            i++;
            continue;
        }

        // Unknown kind -> abort
        PRINT_TO_CONSOLE_RED("ERROR: profile summary: unknown segment kind=%u\r\n", (unsigned)seg.kind);
        break;
    }

    // ----------------------------
    // 3) Rounded runtime printing
    //    < 100s -> 0.1s
    //    >=100s -> 1s
    // ----------------------------
    uint32_t s_int = 0;
    uint32_t s_dec1 = 0;

    if (total_ms < 100000ULL)
    {
        uint64_t ms_r = ((total_ms + 50ULL) / 100ULL) * 100ULL; // round to 100 ms
        uint64_t tenths = ms_r / 100ULL;                        // 0.1s units
        s_int  = (uint32_t)(tenths / 10ULL);
        s_dec1 = (uint32_t)(tenths % 10ULL);
    }
    else
    {
        uint64_t ms_r = ((total_ms + 500ULL) / 1000ULL) * 1000ULL; // round to 1 s
        s_int  = (uint32_t)(ms_r / 1000ULL);
        s_dec1 = 0;
    }

    // Compute revolutions from steps (x1000)
    uint32_t total_revs_x1000 = 0;
    if (STEPS_PER_REVOLUTION > 0)
    {
        uint64_t tmp = total_steps * 1000ULL;
        total_revs_x1000 = (uint32_t)(tmp / (uint64_t)STEPS_PER_REVOLUTION);
    }
    uint32_t total_revs_int  = total_revs_x1000 / 1000UL;
    uint32_t total_revs_frac = total_revs_x1000 % 1000UL;

    // ----------------------------
    // 4) Print
    // ----------------------------
    PRINT_TO_CONSOLE_CR;
    DEF_PRINT_SEPARATOR;
    PRINT_TO_CONSOLE_GRE("Profile summary\r\n");
    PRINT_TO_CONSOLE("Phases           : %u (bursts=%u, pauses=%u, loops=%u)\r\n",
                     (unsigned)len, (unsigned)raw_bursts, (unsigned)raw_pauses, (unsigned)raw_loops);

    if (total_ms < 100000ULL)
    {
        PRINT_TO_CONSOLE("Estimated runtime: %lu.%01lu s\r\n",
                         (unsigned long)s_int, (unsigned long)s_dec1);
    }
    else
    {
        PRINT_TO_CONSOLE("Estimated runtime: %lu s\r\n", (unsigned long)s_int);
    }

    PRINT_TO_CONSOLE("Total revolutions: %lu.%03lu [rev]\r\n",
                    (unsigned long)total_revs_int,
                    (unsigned long)total_revs_frac);

    PRINT_TO_CONSOLE("Total steps      : %lu [steps]\r\n", (unsigned long)total_steps);

    DEF_PRINT_SEPARATOR;
    PRINT_TO_CONSOLE_CR;
}

static void StartProfile(const segment_t* p, uint8_t len)
{
    cli();
    g_stepCounter = 0;
    g_position = 0;
    sei();

    g_profile = p;
    g_profileLen = len;
    g_segIndex = 0;
    g_pauseDeadline = 0;
    g_segStarted = false;
    g_profileActive = true;

    // Reset loop state
    g_loopActive = false;
    g_loopStartIndex = 0;
    g_loopRemaining = 0;

    PrintProfileSummary(p, len);
}

static void StartSteps(bool forward, uint16_t rev_x100, uint16_t steps)
{
    uint32_t stepHz = RevX100_ToStepHz(rev_x100);

    g_suppressStatusPrint = true;
    setupTimer1(stepHz);
    g_suppressStatusPrint = false;

    cli();
    g_forward        = forward;
    g_burstRemaining = (uint32_t)steps;   // steps, not revs
    g_enabled        = true;
    sei();

    printStatus();
}

// Read a segment from PROGMEM profile into RAM
static inline void ReadProfileSegment(uint8_t idx, segment_t* out)
{
    // g_profile points to a PROGMEM array
    memcpy_P(out, (const void*)(g_profile + idx), sizeof(segment_t));
}

static void ProfileTask()
{
    if (!g_profileActive) return;

    // Profile completed
    if (g_segIndex >= g_profileLen)
    {
        g_profileActive  = false;
        g_segStarted     = false;
        g_pauseDeadline  = 0;

        // Reset loop state
        g_loopActive     = false;
        g_loopStartIndex = 0;
        g_loopRemaining  = 0;

        g_loopTotalIters = 0;
        g_loopIter       = 0;
        g_loopEndIndex   = 0;

        enablePulses(false);

        PRINT_TO_CONSOLE_CR;
        DEF_PRINT_SEPARATOR;
        PRINT_TO_CONSOLE_GRE("Profile completed successfully\r\n");
        DEF_PRINT_SEPARATOR;
        PRINT_TO_CONSOLE_CR;

        printStatus();
        return;
    }

    // Read current segment from PROGMEM
    segment_t seg;
    ReadProfileSegment(g_segIndex, &seg);

    // ------------------------
    // SEG_LOOP
    // ------------------------
    if (seg.kind == SEG_LOOP)
    {
        uint8_t  startIdx = (uint8_t)(seg.pause_ms & 0xFF);
        uint16_t count    = seg.revs;

        // Safety: we should reach SEG_LOOP only when not generating pulses
        if (g_enabled || (g_burstRemaining != 0))
        {
            g_profileActive = false;
            enablePulses(false);
            PRINT_TO_CONSOLE_RED("ERROR: SEG_LOOP reached while burst still active. Profile stopped.\r\n");
            return;
        }

        // Basic validation
        if (count == 0 || startIdx >= g_profileLen || startIdx >= g_segIndex)
        {
            g_profileActive = false;
            enablePulses(false);
            PRINT_TO_CONSOLE_RED("ERROR: SEG_LOOP invalid (startIdx=%u, count=%u). Profile stopped.\r\n",
                                 (unsigned)startIdx, (unsigned)count);
            return;
        }

        // Robustness: prevent nested/dirty loops (single loop directive only)
        if (!g_loopActive)
        {
            g_loopActive     = true;
            g_loopStartIndex = startIdx;
            g_loopEndIndex   = g_segIndex;

            // "count" is total iterations; body already executed once before reaching SEG_LOOP
            g_loopRemaining  = (count > 0) ? (uint16_t)(count - 1) : 0;

            g_loopTotalIters = count;
            g_loopIter       = 1;  // we just completed iteration #1
        }
        else
        {
            // If we encounter SEG_LOOP again while active, it must be the same one
            if ((g_loopEndIndex != g_segIndex) || (g_loopStartIndex != startIdx))
            {
                g_profileActive = false;
                enablePulses(false);
                PRINT_TO_CONSOLE_RED("ERROR: nested/dirty loop detected. Profile stopped.\r\n");
                return;
            }
        }

        if (g_loopRemaining > 0)
        {
            g_loopRemaining--;
            g_loopIter++;                 // starting next iteration now
            g_segIndex = g_loopStartIndex;

            // Critical: reset segment state when jumping back
            g_segStarted    = false;
            g_pauseDeadline = 0;
        }
        else
        {
            // Exit loop
            g_loopActive     = false;
            g_loopStartIndex = 0;
            g_loopRemaining  = 0;

            g_loopTotalIters = 0;
            g_loopIter       = 0;
            g_loopEndIndex   = 0;

            // Clean segment states on loop exit too (requested)
            g_segStarted    = false;
            g_pauseDeadline = 0;

            g_segIndex++; // continue after SEG_LOOP
        }

        return;
    }

    // ------------------------
    // SEG_PAUSE
    // ------------------------
    if (seg.kind == SEG_PAUSE)
    {
        if (g_pauseDeadline == 0)
        {
            enablePulses(false);
            g_pauseDeadline = millis() + seg.pause_ms;
        }

        if ((int32_t)(millis() - g_pauseDeadline) >= 0)
        {
            g_pauseDeadline = 0;
            g_segIndex++;
        }
        return;
    }

    // ------------------------
    // SEG_BURST
    // ------------------------
    if (seg.kind == SEG_BURST)
    {
        if (!g_segStarted)
        {
            StartBurst(seg.forward, seg.rev_x100, seg.revs);
            g_segStarted = true;
            return;
        }

        // Burst done
        if ((g_burstRemaining == 0) && (!g_enabled))
        {
            g_segStarted = false;
            g_segIndex++;
        }

        return;
    }

    // ------------------------
    // SEG_STEPS
    // ------------------------
    if (seg.kind == SEG_STEPS)
    {
        if (!g_segStarted)
        {
            // NOTE: for SEG_STEPS we use seg.revs field as "steps" (as per profile definitions)
            StartSteps(seg.forward, seg.rev_x100, seg.revs);
            g_segStarted = true;
            return;
        }

        // Steps burst done
        if ((g_burstRemaining == 0) && (!g_enabled))
        {
            g_segStarted = false;
            g_segIndex++;
        }

        return;
    }

    // ------------------------
    // Unknown kind -> fail fast
    // ------------------------
    g_profileActive = false;
    enablePulses(false);
    PRINT_TO_CONSOLE_RED("ERROR: Unknown segment kind=%u. Profile stopped.\r\n", (unsigned)seg.kind);
}






void setup()
{
    // Configure A/B pins as outputs
    pinMode(A_PIN, OUTPUT);
    pinMode(B_PIN, OUTPUT);
    

    // Configure LED pin as output
    pinMode(LED_BUILTIN, OUTPUT);
    digitalWrite(LED_BUILTIN, LOW);

    // Initialize quadrature state
    g_quadIndex = 0;
    ApplyQuadOutputs();

    // Start serial console
    Serial.begin(115200);
    while (!Serial) { /* wait for USB serial (if needed) */ }

    // Enable printf
    fdevopen(&Serial_putchar, 0);

    // Welcome Message
    printWelcome();

    // Configure Timer1 with default step frequency
    setupTimer1(g_stepFrequency);
}



void loop()
{
    // Simple serial line buffer
    static char    cmdBuf[32];
    static uint8_t cmdPos = 0;

    while (Serial.available() > 0)
    {
        char c = Serial.read();

        if ( (c == '\r') || (c == '\n') )
        {
            // Echo
            PRINT_TO_CONSOLE_CR;

            // End of line: terminate string and process
            cmdBuf[cmdPos] = '\0';
            if (cmdPos > 0)
            {
                processCommand(cmdBuf);
            }
            cmdPos = 0; // reset buffer
        }
        else
        {
            // Echo
            PRINT_TO_CONSOLE("%c", c);

            // Store character if space available
            if (cmdPos < sizeof(cmdBuf) - 1)
            {
                cmdBuf[cmdPos++] = c;
            }
            // else: overflow -> silently truncate
        }
    }

    // Run Profile Task
    ProfileTask();
}



// Configure Timer1 in CTC mode to generate interrupts at "stepHz"
void setupTimer1(uint32_t stepHz)
{
    if (stepHz < MIN_STEP_FREQUENCY) stepHz = MIN_STEP_FREQUENCY;
    if (stepHz > MAX_STEP_FREQUENCY) stepHz = MAX_STEP_FREQUENCY;
    g_stepFrequency = stepHz;

    // Choose prescaler and OCR1A
    // We try prescalers: 1, 8, 64, 256, 1024
    const uint16_t prescalerValues[5] = {1, 8, 64, 256, 1024};
    const uint8_t  prescalerBits[5]   = {
        (1 << CS10),                   // prescaler 1
        (1 << CS11),                   // prescaler 8
        (1 << CS11) | (1 << CS10),     // prescaler 64
        (1 << CS12),                   // prescaler 256
        (1 << CS12) | (1 << CS10)      // prescaler 1024
    };

    bool found = false;

    for (uint8_t i = 0; i < 5; ++i)
    {
        uint32_t presc = prescalerValues[i];
        uint32_t ocr   = (F_CPU / (presc * stepHz)) - 1UL;
        if (ocr <= 0xFFFFUL)
        {
            chosenOCR = (uint16_t)ocr;
            chosenCS  = prescalerBits[i];
            found     = true;
            break; // smallest prescaler that fits
        }
    }

    if (!found)
    {
        // If not found (very low frequency), fallback to max prescaler and max OCR
        chosenOCR = 0xFFFF;
        chosenCS  = prescalerBits[4]; // 1024
    }

    cli(); // Disable interrupts during reconfiguration

    // Stop Timer1
    TCCR1B = 0;

    // Set CTC mode (Clear Timer on Compare Match) with OCR1A as TOP
    TCCR1A = 0;
    TCCR1B = (1 << WGM12); // CTC mode, prescaler bits will be OR'ed below

    // Set compare value
    OCR1A = chosenOCR;

    // Reset counter
    TCNT1 = 0;

    // Enable compare match A interrupt
    TIMSK1 |= (1 << OCIE1A);

    // Start Timer1 with chosen prescaler
    TCCR1B |= chosenCS;

    sei(); // Re-enable interrupts

    // Print Status (optional)
    if (!g_suppressStatusPrint)
    {
        printStatus();
    }
}



// Parse and execute a single command line
void processCommand(const char *cmd)
{
    // Skip leading spaces
    while (*cmd == ' ' || *cmd == '\t') cmd++;

    if (*cmd == '\0')
    {
        return;
    }

    char c0 = toupper(*cmd);

    switch (c0)
    {
        case 'F':   // F<rev_per_sec> where rev_per_sec may contain up to 2 decimals (e.g., F1.25)
        {
            cmd++; // skip 'F'

            // Skip spaces
            while (*cmd == ' ' || *cmd == '\t') cmd++;

            // Parse decimal number as fixed point (x100)
            // Example: "3.75" -> 375
            uint32_t rev_x100 = 0;
            bool anyDigit = false;
            bool afterDecimal = false;
            uint8_t decimalDigits = 0;

            while ( (*cmd >= '0' && *cmd <= '9') || (*cmd == '.') || (*cmd == ',') )
            {
                if ( (*cmd == '.') || (*cmd == ',') )
                {
                    if (afterDecimal)
                    {
                        // Second dot not allowed -> stop parsing
                        break;
                    }
                    afterDecimal = true;
                    cmd++;
                    continue;
                }

                // digit
                anyDigit = true;
                uint8_t d = (uint8_t)(*cmd - '0');

                if (!afterDecimal)
                {
                    // integer part
                    rev_x100 = rev_x100 * 10U + d;
                }
                else if (decimalDigits < 2)
                {
                    // fractional part (up to 2 digits)
                    rev_x100 = rev_x100 * 10U + d;
                    decimalDigits++;
                }
                // extra decimals are ignored

                cmd++;
            }

            if (!anyDigit)
            {
                PRINT_TO_CONSOLE_RED("ERROR: Frequency missing. Usage: F<rev/s> e.g. F1.25\r\n");
                break;
            }

            // If only 1 decimal digit, scale by 10 to get x100
            while (decimalDigits < 2)
            {
                rev_x100 *= 10U;
                decimalDigits++;
            }

            // --- Convert rev_x100 (rev/s *100) to steps per second ---
            //   stepHz = round( (rev_x100 / 100) * STEPS_PER_REVOLUTION )
            //
            //   Implemented as:
            //   stepHz = (rev_x100 * STEPS_PER_REVOLUTION + 50) / 100
            uint64_t mul = (uint64_t)rev_x100 * (uint64_t)STEPS_PER_REVOLUTION;
            uint32_t stepHz = (uint32_t)((mul + 50ULL) / 100ULL);  // +50 -> rounding

            // Clamp to allowed range
            if (stepHz < MIN_STEP_FREQUENCY)
            {
                stepHz = MIN_STEP_FREQUENCY;
            }
            else if (stepHz > MAX_STEP_FREQUENCY)
            {
                stepHz = MAX_STEP_FREQUENCY;
            }

            // --- Print requested vs effective frequency ---
            // Requested rev/s = rev_x100 / 100
            uint32_t req_int  = rev_x100 / 100U;
            uint32_t req_frac = rev_x100 % 100U;

            // Effective rev/s (x1000) from stepHz:
            //   rev_eff = stepHz / STEPS_PER_REVOLUTION
            uint32_t rev_eff_x1000 = 0;
            if (STEPS_PER_REVOLUTION > 0U)
            {
                uint64_t tmp = (uint64_t)stepHz * 1000ULL;
                rev_eff_x1000 = (uint32_t)(tmp / (uint64_t)STEPS_PER_REVOLUTION);
            }
            uint32_t eff_int  = rev_eff_x1000 / 1000U;
            uint32_t eff_frac = rev_eff_x1000 % 1000U;

            PRINT_TO_CONSOLE_CR;
            PRINT_TO_CONSOLE("Requested frequency: %lu.%02lu [rev/s]\r\n",
                                (unsigned long)req_int,
                                (unsigned long)req_frac);
            PRINT_TO_CONSOLE("Effective frequency: %lu.%03lu [rev/s]  (%lu steps/s)\r\n",
                                (unsigned long)eff_int,
                                (unsigned long)eff_frac,
                                (unsigned long)stepHz);
            PRINT_TO_CONSOLE_CR;

            // Actually configure timer
            setupTimer1(stepHz);
        }
        break;

        case 'B':   // B<revolutions>
        {
            cmd++; // skip 'B'
            // Skip spaces
            while (*cmd == ' ' || *cmd == '\t') cmd++;

            // Parse unsigned integer (number of turbine revolutions)
            uint32_t revolutions = 0;
            bool     any         = false;

            while (*cmd >= '0' && *cmd <= '9')
            {
                any = true;
                revolutions = revolutions * 10U + (uint32_t)(*cmd - '0');
                cmd++;
            }

            if (!any || revolutions == 0)
            {
                PRINT_TO_CONSOLE_RED("ERROR: burst revolutions must be > 0. Usage: B<rev> e.g. B100\r\n");
            }
            else
            {
                if (g_enabled)
                {
                    PRINT_TO_CONSOLE_RED("ERROR: To start burst mode, pulse generation must be disabled first.\r\n");
                }
                else
                {
                    // Convert revolutions to steps: steps = revolutions * STEPS_PER_REVOLUTION
                    uint64_t steps64 = (uint64_t)revolutions * (uint64_t)STEPS_PER_REVOLUTION;
                    uint32_t steps   = (steps64 > 0xFFFFFFFFULL) ? 0xFFFFFFFFUL : (uint32_t)steps64;

                    PRINT_TO_CONSOLE_CR;
                    PRINT_TO_CONSOLE_CR;
                    DEF_PRINT_SEPARATOR;
                    PRINT_TO_CONSOLE_CYA(
                        "Execute %lu revolutions (%lu steps), then stop.\r\n",
                        (unsigned long)revolutions,
                        (unsigned long)steps
                    );
                    DEF_PRINT_SEPARATOR;
                    PRINT_TO_CONSOLE_CR;
                    PRINT_TO_CONSOLE_CR;

                    cli();
                    g_stepCounter    = 0;
                    g_position       = 0;
                    g_burstRemaining = steps;
                    g_enabled        = true;
                    sei();
                }
            }
        }
        break;

        case 'D':   // D0 or D1
        {
            cmd++; // skip 'D'
            // Skip spaces
            while (*cmd == ' ' || *cmd == '\t') cmd++;

            if (*cmd == '0')
            {
                g_forward = false;

                PRINT_TO_CONSOLE_CR;
                PRINT_TO_CONSOLE_CR;
                DEF_PRINT_SEPARATOR;
                PRINT_TO_CONSOLE_CYA("Direction set to REVERSE\r\n");
                DEF_PRINT_SEPARATOR;
                PRINT_TO_CONSOLE_CR;
                PRINT_TO_CONSOLE_CR;
            }
            else if (*cmd == '1')
            {
                g_forward = true;
                PRINT_TO_CONSOLE_CR;
                PRINT_TO_CONSOLE_CR;
                DEF_PRINT_SEPARATOR;
                PRINT_TO_CONSOLE_CYA("Direction set to FORWARD\r\n");
                DEF_PRINT_SEPARATOR;
                PRINT_TO_CONSOLE_CR;
                PRINT_TO_CONSOLE_CR;
            }
            else
            {
                PRINT_TO_CONSOLE_RED("ERROR: usage D0 (REVERSE) or D1 (FORWARD)\r\n");
            }

            printStatus();
        }
        break;

        case 'E':   // E0 or E1 -> Enable/Disable pulses
        {
            cmd++; // skip 'E'
            while (*cmd == ' ' || *cmd == '\t') cmd++;

            if (*cmd == '0')
            {
                enablePulses(false);

                PRINT_TO_CONSOLE_CR;
                PRINT_TO_CONSOLE_CR;
                DEF_PRINT_SEPARATOR;
                PRINT_TO_CONSOLE_RED("Pulses DISABLED\r\n");
                DEF_PRINT_SEPARATOR;
                PRINT_TO_CONSOLE_CR;
                PRINT_TO_CONSOLE_CR;
            }
            else if (*cmd == '1')
            {
                enablePulses(true);

                PRINT_TO_CONSOLE_CR;
                PRINT_TO_CONSOLE_CR;
                DEF_PRINT_SEPARATOR;
                PRINT_TO_CONSOLE_GRE("Pulses ENABLED\r\n");
                DEF_PRINT_SEPARATOR;
                PRINT_TO_CONSOLE_CR;
                PRINT_TO_CONSOLE_CR;
            }
            else
            {
                PRINT_TO_CONSOLE("ERROR: usage E0 (DISABLE) or E1 (ENABLE)\r\n");
            }

            printStatus();
        }
        break;

        case 'P':   // Run predefined dynamic test profile
        {
            cmd++; // skip 'P'
            while (*cmd == ' ' || *cmd == '\t') cmd++;

            if (g_profileActive)
            {
                PRINT_TO_CONSOLE_RED("ERROR: profile already running. Disable/stop first.\r\n");
            }
            else
            {
                // Ensure pulses are disabled before starting a scripted profile
                enablePulses(false);

                // Print Message
                PRINT_TO_CONSOLE_CR;
                PRINT_TO_CONSOLE_CR;
                DEF_PRINT_SEPARATOR;
                PRINT_TO_CONSOLE_GRE("Run dynamic test: P%c\r\n", *cmd);
                DEF_PRINT_SEPARATOR;
                PRINT_TO_CONSOLE_CR;

                // Parse test index (only 1 digit for now)
                switch(*cmd)
                {
                    case '1': {START_PROFILE(1);} break;
                    case '2': {START_PROFILE(2);} break;
                    case '3': {START_PROFILE(3);} break;
                    case '4': {START_PROFILE(4);} break;
                    case '5': {START_PROFILE(5);} break;
                    case '6': {START_PROFILE(6);} break;
                    case '7': {START_PROFILE(7);} break;
                    case '8': {START_PROFILE(8);} break;
                    case '9': {START_PROFILE(9);} break;
                    case 'A':
                    case 'a': {START_PROFILE(10);} break;
                    case 'B':
                    case 'b': {START_PROFILE(11);} break;
                    case 'C':
                    case 'c': {START_PROFILE(12);} break;
                    case 'D':
                    case 'd': {START_PROFILE(13);} break;
                    case 'E':
                    case 'e': {START_PROFILE(14);} break;
                    case 'F':
                    case 'f': {START_PROFILE(15);} break;
                    case 'G':
                    case 'g': {START_PROFILE(16);} break;
                    case 'H':
                    case 'h': {START_PROFILE(17);} break;
                    default:
                    {
                        PRINT_TO_CONSOLE_RED("ERROR: usage P<%c> not recognized\r\n", *cmd);
                    }
                }
            }
        }
        break;

        case 'R':   // Reset counters
        {
            PRINT_TO_CONSOLE_CR;
            PRINT_TO_CONSOLE_CR;
            DEF_PRINT_SEPARATOR;
            PRINT_TO_CONSOLE_RED("Counters reset to 0.\r\n");
            DEF_PRINT_SEPARATOR;
            PRINT_TO_CONSOLE_CR;
            PRINT_TO_CONSOLE_CR;

            cli();
            g_stepCounter = 0;
            g_position    = 0;
            sei();

            printStatus();
        }
        break;

        case 'S':   // Status
        {
            printStatus();
        }
        break;

        case 'H':   // Help
        {
            printHelp();
        }
        break;

        case 'Z':
        {
            PRINT_TO_CONSOLE_CR;
            PRINT_TO_CONSOLE_CR;
            PRINT_TO_CONSOLE_RED("Reboot Arduino!\r\n");
            delay(1000);
            wdt_enable(WDTO_15MS);
            while (true) {}
        }
        break;

        default:
        {
            PRINT_TO_CONSOLE_CR;
            PRINT_TO_CONSOLE_CR;
            PRINT_TO_CONSOLE_RED("Unknown command: %c\r\n", c0);
            PRINT_TO_CONSOLE_CR;
            PRINT_TO_CONSOLE_CR;

            printHelp();
        }
        break;
    }
}



void printHelp()
{
    PRINT_TO_CONSOLE_CR;
    PRINT_TO_CONSOLE_GRE("Commands Available:\r\n");
    PRINT_TO_CONSOLE_YEL("F<rev/s> : set turbine revolution frequency\r\n");
    PRINT_TO_CONSOLE_YEL("B<rev>   : generate the specified number of turbine revolutions\r\n");
    PRINT_TO_CONSOLE_CYA("D0       : set direction REVERSE\r\n");
    PRINT_TO_CONSOLE_CYA("D1       : set direction FORWARD\r\n");
    PRINT_TO_CONSOLE_CYA("E0       : E0 : disable pulses (hold last A/B state, LED off)\r\n");
    PRINT_TO_CONSOLE_CYA("E1       : enable pulses\r\n");
    PRINT_TO_CONSOLE_PUR("P        : run Profile <n>\r\n");
    PRINT_TO_CONSOLE_CYA("R        : reset counters to 0\r\n");
    PRINT_TO_CONSOLE_CYA("S        : show current status\r\n");
    PRINT_TO_CONSOLE_CYA("H        : show this help\r\n");
    PRINT_TO_CONSOLE_RED("Z        : Reboot Arduino\r\n");
    PRINT_TO_CONSOLE_CR;
}



void printStatus()
{
    uint32_t steps;
    int32_t  pos;

    cli();
    steps = g_stepCounter;
    pos   = g_position;
    uint32_t stepHz = g_stepFrequency;
    sei();

    // Advice if a Profile is running
    if (g_profileActive)
    {
        PRINT_TO_CONSOLE_CR;
        if ( (g_loopTotalIters > 0) && (g_loopIter > 0) )
        {
            PRINT_TO_CONSOLE_RED("Profile is running - Phase %u (cycle %u/%u)\r\n",
                                (unsigned)(g_segIndex + 1),
                                (unsigned)g_loopIter,
                                (unsigned)g_loopTotalIters);
        }
        else
        {
            PRINT_TO_CONSOLE_RED("Profile is running - Phase %u\r\n", (unsigned)(g_segIndex + 1));
        }
    }

    // --- Revolutions per second (fixed-point x1000) ---
    uint32_t rev_x1000 = 0;
    if (STEPS_PER_REVOLUTION > 0)
    {
        // rev/s = stepHz / STEPS_PER_REVOLUTION
        // Multiply by 1000 for 3 decimal digits
        uint64_t tmp = (uint64_t)stepHz * 1000ULL;
        rev_x1000 = (uint32_t)((tmp + (STEPS_PER_REVOLUTION / 2U)) / (uint64_t)STEPS_PER_REVOLUTION);
    }

    uint32_t rev_int  = rev_x1000 / 1000UL;
    uint32_t rev_frac = rev_x1000 % 1000UL;

    // --- Channel frequency (A/B) in Hz (fixed-point x1000) ---
    // One full period on A (or B) = 4 quadrature steps
    uint32_t ch_x1000 = 0;
    {
        const uint32_t STEPS_PER_CHANNEL_PERIOD = 4UL;
        uint64_t tmp = (uint64_t)stepHz * 1000ULL;
        ch_x1000 = (uint32_t)((tmp + (STEPS_PER_CHANNEL_PERIOD / 2U)) / (uint64_t)STEPS_PER_CHANNEL_PERIOD);
    }

    uint32_t ch_int  = ch_x1000 / 1000UL;
    uint32_t ch_frac = ch_x1000 % 1000UL;

    // --- Total revolutions generated (from total steps) ---
    uint32_t revtot_x1000 = 0;
    if (STEPS_PER_REVOLUTION > 0)
    {
        uint64_t tmp = (uint64_t)steps * 1000ULL;
        revtot_x1000 = (uint32_t)(tmp / STEPS_PER_REVOLUTION);
    }
    uint32_t revtot_int  = revtot_x1000 / 1000UL;
    uint32_t revtot_frac = revtot_x1000 % 1000UL;

    // --- Print status ---
    PRINT_TO_CONSOLE("Step frequency      : %lu [steps/s]\r\n",
                     (unsigned long)stepHz);
    PRINT_TO_CONSOLE("Revolutions/sec     : %lu.%03lu [rev/s]\r\n",
                     (unsigned long)rev_int,
                     (unsigned long)rev_frac);
    PRINT_TO_CONSOLE("Channel frequency   : %lu.%03lu [Hz] (A/B as seen on scope)\r\n",
                     (unsigned long)ch_int,
                     (unsigned long)ch_frac);

    // --- Print status (Timer configuration) ---
    #if 0
    PRINT_TO_CONSOLE("Timer1: OCR1A = %u, prescaler = ", (unsigned int)chosenOCR);
    if      (chosenCS == (1 << CS10))                   PRINT_TO_CONSOLE("1");
    else if (chosenCS == (1 << CS11))                   PRINT_TO_CONSOLE("8");
    else if (chosenCS == ((1 << CS11) | (1 << CS10)))   PRINT_TO_CONSOLE("64");
    else if (chosenCS == (1 << CS12))                   PRINT_TO_CONSOLE("256");
    else if (chosenCS == ((1 << CS12) | (1 << CS10)))   PRINT_TO_CONSOLE("1024");
    else                                                PRINT_TO_CONSOLE("UNKNOWN");
    PRINT_TO_CONSOLE_CR;
    #endif

    // --- Print status (continue) ---
    PRINT_TO_CONSOLE("Direction           : ");
    if (g_forward) {PRINT_TO_CONSOLE_GRE("FORWARD");}
              else {PRINT_TO_CONSOLE_YEL("REVERSE");}
    PRINT_TO_CONSOLE_CR;

    PRINT_TO_CONSOLE("Enabled             : ");
    if (g_enabled) {PRINT_TO_CONSOLE_GRE("YES");}
              else {PRINT_TO_CONSOLE_RED("NO");}
    PRINT_TO_CONSOLE_CR;

    PRINT_TO_CONSOLE("Total steps         : %lu\r\n", steps);
    PRINT_TO_CONSOLE_GRE("Total revolutions   : %lu.%03lu [rev]\r\n", (unsigned long)revtot_int, (unsigned long)revtot_frac);
    PRINT_TO_CONSOLE("Position            : %ld\r\n", pos);
}


void printWelcome()
{
    // Welcome Message
    PRINT_TO_CONSOLE_CR;
    PRINT_TO_CONSOLE_CR;
    PRINT_TO_CONSOLE_CR;
    PRINT_TO_CONSOLE_CR;
    DEF_PRINT_SEPARATOR;
    PRINT_TO_CONSOLE("**** Arduino Quadrature Generator by Frank, V1.8 (04/02/2026)\r\n");
    DEF_PRINT_SEPARATOR;
    PRINT_TO_CONSOLE_CR;
    PRINT_TO_CONSOLE_CR;
    printHelp();
}
