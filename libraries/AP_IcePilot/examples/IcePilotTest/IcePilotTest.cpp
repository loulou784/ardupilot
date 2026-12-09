/*
  IcePilot FPGA bench test, for the board's bring-up: everything the FPGA
  does, through the HAL drivers that ArduPilot uses (hal.rcout, hal.rcin,
  hal.util), with any HAL that has the IcePilot glue (Linux, QNX).

    ./IcePilotTest

  - at start: the gateware check (reflashes the FPGA if it differs from
    the gateware in this program's ROMFS), then the FPGA clock measurement
  - prints, once a second: the FPGA's STATUS, the safety button, the PPM
    channels, the measured FPGA clock, and the SPI error count
  - plays a rising scale on the buzzer at start, and beeps on each press
    of the safety button
  - cycles the RGB LED: red, green, blue, white, off, 1 s each. The
    safety LED shows the safety state (blinks: safety on; lit: off)
  - drives the 16 outputs: the PPM channels when a receiver sends, else a
    sweep from 1000 to 2000 us (CH1) with each next channel 50 us
    further.  Outputs start with safety on (no pulses); a press of the
    safety button toggles safety, as BRD_SAFETYOPTION does in a vehicle

  Remove the propellers: the outputs are live once safety is off.
 */

#include <AP_HAL/AP_HAL.h>

#include <AP_IcePilot/AP_IcePilot.h>
#include <RC_Channel/RC_Channel.h>

#if AP_ICEPILOT_ENABLED

void setup();
void loop();

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

// RC_Channels, as in a vehicle: AP_RCProtocol's decoders (CRSF) need rc(),
// and a HAL's RCInput may run them
class RC_Channel_IcePilotTest : public RC_Channel {};
class RC_Channels_IcePilotTest : public RC_Channels
{
public:
    RC_Channel_IcePilotTest obj_channels[NUM_RC_CHANNELS];
    const RC_Channel_IcePilotTest *channel(const uint8_t chan) const override {
        return chan < NUM_RC_CHANNELS ? &obj_channels[chan] : nullptr;
    }
    RC_Channel_IcePilotTest *channel(const uint8_t chan) override {
        return chan < NUM_RC_CHANNELS ? &obj_channels[chan] : nullptr;
    }
protected:
    int8_t flight_mode_channel_number() const override { return 5; }
};
#define RC_CHANNELS_SUBCLASS RC_Channels_IcePilotTest
#define RC_CHANNEL_SUBCLASS RC_Channel_IcePilotTest
#include <RC_Channel/RC_Channels_VarInfo.h>
static RC_Channels_IcePilotTest rc_channels;

static AP_IcePilot *fpga;
static bool last_pressed;
static uint32_t last_print_ms, last_led_ms, last_out_ms, tone_end_ms;
static uint8_t led_step;

static void tone(float hz, uint32_t ms)
{
    hal.util->toneAlarm_set_buzzer_tone(hz, 1.0f, ms);
    tone_end_ms = AP_HAL::millis() + ms;
}

void setup()
{
    hal.console->printf("IcePilot FPGA bench test\n");
    rc().init();   // also starts AP_RCProtocol
    uint16_t version, build_id;
    if (AP_IcePilot::embedded_gateware_id(version, build_id)) {
        hal.console->printf("Gateware in this program: %04x build %04x\n", version, build_id);
    }
    // the HAL's RCOutput::init() has already run AP_IcePilot::init()
    fpga = &AP::icepilot();
    if (!fpga->init()) {
        hal.console->printf("No FPGA\n");
        return;
    }
    hal.console->printf("FPGA protocol %u.%u, build %04x\n",
                        fpga->version() >> 8, fpga->version() & 0xFF, fpga->build_id());

    // a rising scale: C5 E5 G5 C6
    static const float scale[] { 523.25f, 659.25f, 783.99f, 1046.5f };
    for (float hz : scale) {
        hal.util->toneAlarm_set_buzzer_tone(hz, 1.0f, 150);
        hal.scheduler->delay(150);
    }
    hal.util->toneAlarm_set_buzzer_tone(0, 0, 0);

    for (uint8_t ch = 0; ch < AP_IcePilot::NUM_OUTPUTS; ch++) {
        hal.rcout->enable_ch(ch);
    }
    hal.console->printf("Outputs enabled, safety on: press the safety button to toggle it\n");
}

void loop()
{
    if (!fpga->present()) {
        hal.scheduler->delay(1000);
        return;
    }
    const uint32_t now = AP_HAL::millis();

    // safety button: a press toggles safety
    const bool pressed = fpga->safety_pressed();
    if (pressed && !last_pressed) {
        if (hal.util->safety_switch_state() == AP_HAL::Util::SAFETY_ARMED) {
            hal.rcout->force_safety_on();
            hal.console->printf("Safety ON: no pulses\n");
            tone(1000, 100);
        } else {
            hal.rcout->force_safety_off();
            hal.console->printf("Safety OFF: outputs live\n");
            tone(2000, 100);
        }
    }
    last_pressed = pressed;
    if (tone_end_ms != 0 && int32_t(now - tone_end_ms) >= 0) {
        hal.util->toneAlarm_set_buzzer_tone(0, 0, 0);
        tone_end_ms = 0;
    }

    // RGB cycle
    if (now - last_led_ms >= 1000) {
        last_led_ms = now;
        static const uint8_t colours[] { 0b001, 0b010, 0b100, 0b111, 0b000 };
        static const char *names[] { "red", "green", "blue", "white", "off" };
        const uint8_t i = led_step % ARRAY_SIZE(colours);
        const uint8_t c = colours[i];
        fpga->set_rgb(c & 1, (c >> 1) & 1, (c >> 2) & 1);
        hal.console->printf("  RGB %s\n", names[i]);
        led_step++;
    }

    // outputs at 50 Hz: PPM passthrough, or the sweep
    if (now - last_out_ms >= 20) {
        last_out_ms = now;
        hal.rcin->new_input();
        const uint8_t nrc = hal.rcin->num_channels();
        const uint16_t sweep = 1000 + (now / 4) % 1000;
        hal.rcout->cork();
        for (uint8_t ch = 0; ch < AP_IcePilot::NUM_OUTPUTS; ch++) {
            uint16_t v;
            if (nrc > 0) {
                v = ch < nrc ? hal.rcin->read(ch) : 1500;
            } else {
                v = 1000 + (sweep - 1000 + 50 * ch) % 1000;
            }
            hal.rcout->write(ch, v);
        }
        hal.rcout->push();
    }

    if (now - last_print_ms >= 1000) {
        last_print_ms = now;
        const uint16_t st = fpga->status();
        hal.console->printf("STATUS %04x: button %s, watchdog %s, SERVO_OE %u | safety %s | clock %.4f MHz | SPI errors %u\n",
                            st, (st & 1) ? "PRESSED" : "released", (st & 2) ? "TRIPPED" : "ok",
                            (st >> 2) & 1,
                            hal.util->safety_switch_state() == AP_HAL::Util::SAFETY_ARMED ? "off" : "ON",
                            double(fpga->clock_hz() * 1e-6f),
                            unsigned(fpga->error_count()));
        const uint8_t n = hal.rcin->num_channels();
        if (n == 0) {
            hal.console->printf("  PPM: no frame yet\n");
        } else {
            hal.console->printf("  %s %u ch:", hal.rcin->protocol(), n);
            for (uint8_t i = 0; i < n; i++) {
                hal.console->printf(" %u", hal.rcin->read(i));
            }
            hal.console->printf("\n");
        }
        uint16_t out[AP_IcePilot::NUM_OUTPUTS];
        hal.rcout->read(out, ARRAY_SIZE(out));
        hal.console->printf("  out CH1 %u CH2 %u CH16 %u\n", out[0], out[1], out[15]);
    }

    hal.scheduler->delay(5);
}

AP_HAL_MAIN();

#else

#include <stdio.h>
const AP_HAL::HAL& hal = AP_HAL::get_HAL();
static void setup() { printf("IcePilot FPGA bench test: needs a board with AP_ICEPILOT_ENABLED\n"); }
static void loop() { hal.scheduler->delay(1000); }
AP_HAL_MAIN();

#endif
