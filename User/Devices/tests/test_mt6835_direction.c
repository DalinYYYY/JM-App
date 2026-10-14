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
    spi_status = DRV_EOK;
    puts("PASS: failed SPI reads preserve the last raw count and compensated angle");
}

int main(void)
{
    dev_encoder_t enc = {0};
    dev_encoder_mt6835_create(&enc, MT6805_ID_1);
    test_raw_and_zero(&enc);
    test_motor_configs(&enc);
    test_whole_turn(&enc);
    test_failed_read(&enc);
    return 0;
}
