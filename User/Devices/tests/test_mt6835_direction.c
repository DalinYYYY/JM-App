/* Regression for the production MT6835 driver and encoder adapter.
 * Simulated SPI frames exercise raw reads, zero alignment and feedback sign;
 * this does not simulate motor dynamics or validate hardware wiring. */
#include "dev_encoder_mt6835.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

const mt6835_config_t mt6835_list[MT6835_ID_MAX] = {
    {"host", {1}, {1, 1}, {1, 2}}
};

static uint32_t sample_raw;
static int spi_status;

uint8_t user_assert(uint8_t *file, uint32_t line)
{
    fprintf(stderr, "Production assertion: %s:%u\n", file, line);
    abort();
}

void drv_gpio_write(gpioDrv_t gpio, drvPinState_e state)
{
    (void)gpio;
    (void)state;
}

int drv_spi_transfer(spiDrv_t spi, uint8_t *tx, uint8_t *rx,
                     uint16_t length, uint32_t timeout)
{
    (void)spi;
    (void)tx;
    (void)timeout;
    memset(rx, 0, length);
    return spi_status;
}

int drv_spi_transfer_fast(spiDrv_t spi, const uint8_t *tx, uint8_t *rx,
                          uint16_t length)
{
    (void)spi;
    assert(length == 6u && tx[0] == 0xA0u && tx[1] == 0x03u);
    if (spi_status != DRV_EOK)
        return spi_status;
    memset(rx, 0, length);
    rx[2] = (uint8_t)(sample_raw >> 13);
    rx[3] = (uint8_t)(sample_raw >> 5);
    rx[4] = (uint8_t)((sample_raw << 3) | 7u); /* STATUS bits are not angle. */
    return DRV_EOK;
}

static double angle_error(double actual, double expected)
{
    double delta = fmod(actual - expected, 360.0);
    if (delta > 180.0)
        delta -= 360.0;
    if (delta < -180.0)
        delta += 360.0;
    return delta;
}

static double expected_angle(uint32_t raw, float offset, int direction)
{
    double relative = (double)raw * 360.0 / MT6835_ANGLE_RESOLUTION - offset;
    double angle = fmod(direction * relative, 360.0);
    return angle < 0.0 ? angle + 360.0 : angle;
}

static void check_feedback(dev_encoder_t *enc, float offset, int direction)
{
    dev_mt6835_t *chip = enc->ctx;
    enc->update(enc);
    assert(chip->raw == sample_raw);
    assert(enc->mechanical_angle >= 0.0f && enc->mechanical_angle < 360.0f);
    assert(fabs(angle_error(enc->mechanical_angle,
                           expected_angle(sample_raw, offset, direction))) < 0.0001);
    assert(fabs(chip->mech_angle_org -
                (double)sample_raw * 360.0 / MT6835_ANGLE_RESOLUTION) < 0.00004);
}

static void test_raw_and_zero(dev_encoder_t *enc)
{
    sample_raw = 1673050u;
    float zero = enc->get_raw_deg(enc);
    enc->set_offset(enc, zero);
    for (unsigned repeat = 0; repeat < 4u; ++repeat)
    {
        int direction = (repeat & 1u) ? -1 : 1;
        enc->set_dir(enc, (int8_t)direction);
        assert(enc->get_raw_deg(enc) == zero);
        assert(enc->get_offset(enc) == zero);
        assert(enc->get_dir(enc) == direction);
        enc->update(enc);
        assert(enc->mechanical_angle == 0.0f);
    }
    puts("PASS: raw reading is direction independent; aligned zero survives repeated direction changes");
}

static void test_motor_configs(dev_encoder_t *enc)
{
    const float offsets[] = {287.237f, 180.263f};
    const int directions[] = {-1, 1};
    for (unsigned motor = 0; motor < 2u; ++motor)
    {
        float offset = offsets[motor];
        int direction = directions[motor];
        uint32_t zero = (uint32_t)lround((double)offset * MT6835_ANGLE_RESOLUTION / 360.0);
        enc->set_offset(enc, offset);
        enc->set_dir(enc, (int8_t)direction);
        sample_raw = zero;
        check_feedback(enc, offset, direction);
        double electrical_error = angle_error(enc->mechanical_angle, 0.0) * 14.0;
        assert(fabs(electrical_error) < 0.003);
        assert(cos(electrical_error * 3.141592653589793 / 180.0) > 0.99999);
        /* Positive motion in the calibrated phase frame must give positive
         * feedback, including when raw counts decrease and angle wraps at 0. */
        for (int step = -1; step <= 1; step += 2)
        {
            sample_raw = (uint32_t)((int32_t)zero + direction * step * 2048);
            check_feedback(enc, offset, direction);
            assert(angle_error(enc->mechanical_angle, 0.0) * step > 0.3);
        }
    }
    puts("PASS: both saved motor configurations align electrically and retain the correct feedback sign");
}

static void test_whole_turn(dev_encoder_t *enc)
{
    const float offsets[] = {0.0f, 0.125f, 180.263f, 287.237f, -287.237f, 360.0f, -360.0f};
    unsigned checks = 0u;
    for (unsigned i = 0; i < sizeof(offsets) / sizeof(offsets[0]); ++i)
    {
        for (int direction = -1; direction <= 1; direction += 2)
        {
            enc->set_offset(enc, offsets[i]);
            enc->set_dir(enc, (int8_t)direction);
            for (sample_raw = 0; sample_raw < MT6835_ANGLE_RESOLUTION; sample_raw += 257u)
            {
                check_feedback(enc, offsets[i], direction);
                ++checks;
            }
            sample_raw = MT6835_ANGLE_MASK;
            check_feedback(enc, offsets[i], direction);
            ++checks;
        }
    }
    /* Rounding after adding 360 to a tiny negative angle must not return 360. */
    enc->set_offset(enc, 1e-7f);
    enc->set_dir(enc, 1);
    sample_raw = 0u;
    check_feedback(enc, 1e-7f, 1);
    printf("PASS: %u whole-turn samples, both directions, offset bounds and 0/360 rounding\n", checks);
}

static void test_failed_read(dev_encoder_t *enc)
{
    dev_mt6835_t *chip = enc->ctx;
    enc->set_offset(enc, 287.237f);
    enc->set_dir(enc, -1);
    sample_raw = 1234567u;
    enc->update(enc);
    float previous_angle = enc->mechanical_angle;
    uint32_t failures = chip->read_error_count;
    spi_status = DRV_ERROR;
    for (unsigned i = 0; i < 3u; ++i)
    {
        enc->update(enc);
        assert(chip->raw == sample_raw);
        assert(enc->mechanical_angle == previous_angle);
    }
    assert(chip->read_error_count == failures + 3u);
    /* Consecutive error getter must be pure/reentrant and not clear count on repeat reads. */
    assert(enc->get_err_cnt(enc) == 3u);
    assert(enc->get_err_cnt(enc) == 3u);
    assert(isnan(enc->get_raw_deg(enc)));
    assert(chip->read_error_count == failures + 4u);
    assert(enc->get_err_cnt(enc) == 4u);
    assert(enc->get_err_cnt(enc) == 4u);
    spi_status = DRV_EOK;
    assert(isfinite(enc->get_raw_deg(enc)));
    assert(enc->get_err_cnt(enc) == 0u);
    /* Re-initializing the instance resets consecutive error count cleanly. */
    spi_status = DRV_ERROR;
    enc->update(enc);
    assert(enc->get_err_cnt(enc) == 1u);
    spi_status = DRV_EOK;
    dev_encoder_mt6835_create(enc, MT6805_ID_1);
    assert(enc->get_err_cnt(enc) == 0u);
    puts("PASS: SPI failure holds running feedback, invalidates the calibration read, keeps idempotent err_cnt and recovers");
}

#define MOTOR_LOOP_POS_DIV 10u
#define MOTOR_SCHED_FAULT_BEAT 2u
typedef struct {
    struct { dev_encoder_t encoder; } motor;
    struct { struct { struct { uint16_t enc_err_cnt; uint8_t enc_health; } fb; } motor; } sys;
    uint8_t sched_cnt;
} host_enc_window_loop_t;

static uint8_t fake_health;
static uint8_t host_get_health(struct dev_encoder *enc) { (void)enc; return fake_health; }

static void run_enc_window_step(host_enc_window_loop_t *m)
{
#include "enc_err_window_under_test.inc"
}

static void test_fault_window_peak_hold(dev_encoder_t *enc)
{
    host_enc_window_loop_t loop = {0};
    loop.motor.encoder = *enc;
    loop.motor.encoder.get_health = host_get_health;
    fake_health = 0u;
    /* Start of a 10-beat fault window (beat 3): 9 consecutive SPI errors, then 1 OK on FAULT_BEAT (beat 2). */
    const uint8_t order[10] = {3u, 4u, 5u, 6u, 7u, 8u, 9u, 0u, 1u, 2u};
    for (unsigned i = 0u; i < 9u; ++i)
    {
        spi_status = DRV_ERROR;
        fake_health = (i == 2u) ? 0x02u : 0u;
        loop.motor.encoder.update(&loop.motor.encoder);
        loop.sched_cnt = order[i];
        run_enc_window_step(&loop);
        assert(loop.sys.motor.fb.enc_err_cnt == i + 1u);
    }
    /* Beat 2 (MOTOR_SCHED_FAULT_BEAT): SPI recovers to 0 and health returns 0,
     * yet fault_detect_fast must still observe the 9-frame burst peak and latched health flag. */
    spi_status = DRV_EOK;
    fake_health = 0u;
    loop.motor.encoder.update(&loop.motor.encoder);
    assert(loop.motor.encoder.get_err_cnt(&loop.motor.encoder) == 0u);
    loop.sched_cnt = MOTOR_SCHED_FAULT_BEAT;
    run_enc_window_step(&loop);
    assert(loop.sys.motor.fb.enc_err_cnt == 9u);
    assert(loop.sys.motor.fb.enc_health == 0x02u);
    /* Next window start (beat 3): healthy frame resets both peak and health cleanly. */
    loop.motor.encoder.update(&loop.motor.encoder);
    loop.sched_cnt = 3u;
    run_enc_window_step(&loop);
    assert(loop.sys.motor.fb.enc_err_cnt == 0u && loop.sys.motor.fb.enc_health == 0u);
    puts("PASS: 10kHz->1kHz fault window preserves 9-frame SPI burst peak and transient health flag across FAULT_BEAT");
}

int main(void)
{
    dev_encoder_t enc = {0};
    dev_encoder_mt6835_create(&enc, MT6805_ID_1);
    test_raw_and_zero(&enc);
    test_motor_configs(&enc);
    test_whole_turn(&enc);
    test_failed_read(&enc);
    test_fault_window_peak_hold(&enc);
    return 0;
}
