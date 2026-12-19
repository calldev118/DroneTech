/* quat.c: one attitude-update step, the kind a flight controller runs at
 * 1 to 8 kHz: integrate the gyro rates into the attitude quaternion and
 * renormalise (Chapter 4's q' = q (x) (0, w) / 2). REAL is float or double.
 * Run N steps, then sleep; Renode counts the instructions executed. */
#ifndef REAL
#define REAL float
#endif
#ifndef N
#define N 1000
#endif
typedef struct { REAL w, x, y, z; } quat;
static quat q;
volatile REAL gx, gy, gz;                       /* rad/s */
volatile REAL result;

static void step(REAL dt)
{
    REAL a = gx, b = gy, c = gz, h = (REAL)0.5 * dt;
    quat d = { -q.x * a - q.y * b - q.z * c,  q.w * a + q.y * c - q.z * b,
                q.w * b - q.x * c + q.z * a,  q.w * c + q.x * b - q.y * a };
    q.w += h * d.w; q.x += h * d.x; q.y += h * d.y; q.z += h * d.z;
    REAL n2 = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    REAL k = (REAL)1.5 - (REAL)0.5 * n2;        /* 1/sqrt(n2) near 1 */
    q.w *= k; q.x *= k; q.y *= k; q.z *= k;
}

extern unsigned int _estack;

/* Everything that uses floating point lives in run(), never in Reset_Handler:
 * the compiler may save FPU registers at the very start of a function, before
 * our line that switches the FPU on, and the core then faults (we found this
 * the hard way: the M7 build began Reset_Handler with "vpush {d8-d13}"). */
__attribute__((noinline)) static void run(void)
{
    q.w = 1; q.x = q.y = q.z = 0;               /* no .data copy: set here */
    gx = (REAL)0.10; gy = (REAL)-0.05; gz = (REAL)0.02;
    for (int i = 0; i < N; i++) step((REAL)0.001);
    result = q.w;
}

void Reset_Handler(void)
{
#if defined(__ARM_FP)
    *(volatile unsigned int *)0xE000ED88u |= 0xFu << 20;     /* FPU on */
    __asm volatile ("dsb\n isb" ::: "memory");
#endif
    run();
    __asm volatile ("cpsid i");
    for (;;) __asm volatile ("wfi");                   /* stop: count is final */
}

__attribute__((section(".isr_vector"), used))
void (*const vectors[2])(void) = { (void (*)(void))&_estack, Reset_Handler };
