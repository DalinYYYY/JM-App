/* Exercise the actual power-monitor module; no PWM or motor hardware access. */
#include "dev_power_monitor.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

const dev_power_monitor_config_t power_monitor_list[PM_CH_MAX] = {
    {.name="VBUS", .id=DRV_ADC_1, .channel=DRV_ADC_CH0, .type=PM_CH_VBUS, .scale=10.0f},
    {.name="IBUS", .id=DRV_ADC_INIT, .type=PM_CH_IBUS_SYNTH}
};
int drv_adc_calibration_start(adcNumber_e id) { (void)id; return 0; }
int drv_adc_start(adcNumber_e id) { (void)id; return 0; }
int drv_adc_start_dma(adcNumber_e id, uint32_t *data, uint16_t size)
{ (void)id; (void)data; (void)size; return 0; }

static void input(float current)
{
    dev_power_monitor_synthesize_ibus(2*current, -2*current, 0, .75f, .25f, .5f);
}

int main(void)
{
    dev_power_monitor_init(&dev_power_monitor);
    assert(dev_power_monitor_has_channel(PM_CH_IBUS_SYNTH));
    assert(!dev_power_monitor_has_channel(PM_CH_IBUS_HW));
    for (int i=0; i<3000; ++i) input(2.0f);
    assert(fabsf(dev_power_monitor.ibus - 2.0f) < .0001f);
    assert(fabsf(dev_power_monitor.ibus_telemetry - 2.0f) < .0001f);

    /* Three identical duties have no line voltage, even with ADC offsets. */
    dev_power_monitor_reset_synth_ibus();
    for (int i=0; i<100; ++i)
        dev_power_monitor_synthesize_ibus(.2f, -.1f, .3f, .5f, .5f, .5f);
    assert(dev_power_monitor.ibus == 0 && dev_power_monitor.ibus_telemetry == 0);

    /* A common current error and a common duty shift cannot create bus power. */
    for (int i=0; i<3000; ++i)
        dev_power_monitor_synthesize_ibus(102.0f, 98.0f, 100.0f, .8f, .4f, .6f);
    assert(fabsf(dev_power_monitor.ibus - .8f) < .0002f);

    /* Regeneration retains its sign, including after reversing the load. */
    for (int i=0; i<3000; ++i) input(-3.0f);
    assert(fabsf(dev_power_monitor.ibus_telemetry + 3.0f) < .0002f);

    float before_fast = dev_power_monitor.ibus;
    float before_slow = dev_power_monitor.ibus_telemetry;
    dev_power_monitor_synthesize_ibus(NAN, 0, 0, .5f, .3f, .2f);
    dev_power_monitor_synthesize_ibus(1, 0, 0, INFINITY, .3f, .2f);
    assert(dev_power_monitor.ibus == before_fast && dev_power_monitor.ibus_telemetry == before_slow);

    /* Additional telemetry filtering must not slow the protection estimate. */
    dev_power_monitor_reset_synth_ibus();
    for (int i=0; i<20; ++i) input(2.0f);
    assert(dev_power_monitor.ibus > 1.2f && dev_power_monitor.ibus_telemetry < .2f);
    for (int i=0; i<1000; ++i) input(2.0f);
    assert(dev_power_monitor.ibus_telemetry > 1.98f);

    /* 100Hz ripple sampled at 10kHz: evaluate after settling, not startup. */
    double fast_square=0, slow_square=0;
    for (int i=0; i<10000; ++i)
    {
        input(2.0f + sinf((float)i * .06283185307f));
        if (i>=5000)
        {
            float f=dev_power_monitor.ibus-2.0f, s=dev_power_monitor.ibus_telemetry-2.0f;
            fast_square += f*f;
            slow_square += s*s;
        }
    }
    double ratio = sqrt(slow_square / fast_square);
    assert(ratio < .1);
    printf("100Hz ripple RMS: fast %.6f A, telemetry %.6f A, ratio %.4f\n",
           sqrt(fast_square/5000), sqrt(slow_square/5000), ratio);
    dev_power_monitor_reset_synth_ibus();
    assert(dev_power_monitor.ibus == 0 && dev_power_monitor.ibus_telemetry == 0);
    puts("Production power monitor: PASS");
    return 0;
}
