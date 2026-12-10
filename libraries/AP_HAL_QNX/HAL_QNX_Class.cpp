
#include <AP_HAL/AP_HAL.h>
#if CONFIG_HAL_BOARD == HAL_BOARD_QNX

#include <assert.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>

#include <AP_HAL/utility/getopt_cpp.h>
#if AP_SIM_ENABLED
#include <AP_HAL/SIMState.h>
#include <SITL/SITL.h>
#endif
#include "HAL_QNX_Class.h"
#include "AP_HAL_QNX_Private.h"
#include "RCInput_IcePilot.h"
#include <AP_IcePilot/AP_IcePilot_RCOutput.h>

using namespace QNX;

static UARTDriver serial0Driver(true);
static UARTDriver serial1Driver(false);
static UARTDriver serial2Driver(false);
static UARTDriver serial3Driver(false);
static UARTDriver serial4Driver(false);
static UARTDriver serial5Driver(false);
static UARTDriver serial6Driver(false);
static UARTDriver serial7Driver(false);
static UARTDriver serial8Driver(false);
static UARTDriver serial9Driver(false);
static SPIDeviceManager spiDeviceManager;
static AnalogIn analogIn;
static Storage storageDriver;
#if HAL_QNX_GPIO_RPI_ENABLED
static GPIO_RPI gpioDriver;
#else
static GPIO gpioDriver;
#endif
#if AP_ICEPILOT_ENABLED
// the IcePilot FPGA's RC input, outputs and safety switch
static RCInput_IcePilot rcinDriver;
static AP_IcePilot_RCOutput rcoutDriver;
#else
static RCInput rcinDriver;
static RCOutput rcoutDriver;
#endif
static Scheduler schedulerInstance;
static Util utilInstance;
static OpticalFlow opticalFlowDriver;
static Flash flashDriver;

static I2CDeviceManager i2cDeviceManager;
static WSPIDeviceManager wspiDeviceManager;
#if HAL_WITH_DSP
static DSP dspDriver;
#endif
#if AP_SIM_ENABLED
static AP_HAL::SIMState xsimstate;
#endif

static UARTDriver* serialDrivers[] = {
    &serial0Driver,
    &serial1Driver,
    &serial2Driver,
    &serial3Driver,
    &serial4Driver,
    &serial5Driver,
    &serial6Driver,
    &serial7Driver,
    &serial8Driver,
    &serial9Driver,
};

HAL_QNX::HAL_QNX() :
    AP_HAL::HAL(
        &serial0Driver,
        &serial1Driver,
        &serial2Driver,
        &serial3Driver,
        &serial4Driver,
        &serial5Driver,
        &serial6Driver,
        &serial7Driver,
        &serial8Driver,
        &serial9Driver,
        &i2cDeviceManager,
        &spiDeviceManager,
        &wspiDeviceManager,
        &analogIn,
        &storageDriver,
        &serial0Driver,
        &gpioDriver,
        &rcinDriver,
        &rcoutDriver,
        &schedulerInstance,
        &utilInstance,
        &opticalFlowDriver,
        &flashDriver,
#if AP_SIM_ENABLED
        &xsimstate,
#endif
#if HAL_WITH_DSP
        &dspDriver,
#endif
        nullptr)            /* no CAN */
{}

static void _usage(void)
{
    printf("Usage: --serial0 serial0Path --serial1 serial1Path \n");
    printf("Examples:\n");
    printf("\tserial (0 through 9 available):\n");
    printf("\t                  --serial3 /dev/ser1\n");
    printf("\tnetworking tcp:\n");
    printf("\t                  --serial1 tcp:0.0.0.0:5760\n");
    printf("\t                  --serial1 tcp:0.0.0.0:5760:wait\n");
    printf("\tnetworking udp:\n");
    printf("\t                  --serial1 udp:192.168.1.10:14550\n");
    printf("\t                  --serial1 udp:192.168.1.255:14550:bcast\n");
    printf("\t                  --serial1 udpin:0.0.0.0:14550\n");
    printf("\tcustom log path:\n");
    printf("\t                  --log-directory /var/lib/ardupilot/logs\n");
    printf("\t                  -l /var/lib/ardupilot/logs\n");
    printf("\tcustom terrain path:\n");
    printf("\t                  --terrain-directory /var/lib/ardupilot/terrain\n");
    printf("\t                  -t /var/lib/ardupilot/terrain\n");
    printf("\tcustom storage path:\n");
    printf("\t                  --storage-directory /var/lib/ardupilot\n");
    printf("\t                  -s /var/lib/ardupilot\n");
    printf("\tparameter defaults file:\n");
    printf("\t                  --defaults /etc/ardupilot/defaults.parm\n");
}

void HAL_QNX::run(int argc, char* const argv[], Callbacks* callbacks) const
{
    enum long_options {
        CMDLINE_SERIAL0 = 1, // must be in 0-9 order and numbered consecutively
        CMDLINE_SERIAL1,
        CMDLINE_SERIAL2,
        CMDLINE_SERIAL3,
        CMDLINE_SERIAL4,
        CMDLINE_SERIAL5,
        CMDLINE_SERIAL6,
        CMDLINE_SERIAL7,
        CMDLINE_SERIAL8,
        CMDLINE_SERIAL9,
    };

    int opt;
    const struct GetOptLong::option options[] = {
        {"serial0",             true,  0, CMDLINE_SERIAL0},
        {"serial1",             true,  0, CMDLINE_SERIAL1},
        {"serial2",             true,  0, CMDLINE_SERIAL2},
        {"serial3",             true,  0, CMDLINE_SERIAL3},
        {"serial4",             true,  0, CMDLINE_SERIAL4},
        {"serial5",             true,  0, CMDLINE_SERIAL5},
        {"serial6",             true,  0, CMDLINE_SERIAL6},
        {"serial7",             true,  0, CMDLINE_SERIAL7},
        {"serial8",             true,  0, CMDLINE_SERIAL8},
        {"serial9",             true,  0, CMDLINE_SERIAL9},
        {"log-directory",       true,  0, 'l'},
        {"terrain-directory",   true,  0, 't'},
        {"storage-directory",   true,  0, 's'},
        {"defaults",            true,  0, 'd'},
        {"help",                false, 0, 'h'},
        {0,                     false, 0, 0}
    };

    GetOptLong gopt(argc, argv, "l:t:s:h", options);

    /*
      parse command line options
     */
    while ((opt = gopt.getoption()) != -1) {
        switch (opt) {
        case CMDLINE_SERIAL0:
        case CMDLINE_SERIAL1:
        case CMDLINE_SERIAL2:
        case CMDLINE_SERIAL3:
        case CMDLINE_SERIAL4:
        case CMDLINE_SERIAL5:
        case CMDLINE_SERIAL6:
        case CMDLINE_SERIAL7:
        case CMDLINE_SERIAL8:
        case CMDLINE_SERIAL9:
            serialDrivers[opt - CMDLINE_SERIAL0]->set_device_path(gopt.optarg);
            break;
        case 'l':
            utilInstance.set_custom_log_directory(gopt.optarg);
            break;
        case 't':
            utilInstance.set_custom_terrain_directory(gopt.optarg);
            break;
        case 's':
            utilInstance.set_custom_storage_directory(gopt.optarg);
            break;
        case 'd':
            utilInstance.set_custom_defaults_path(gopt.optarg);
            break;
        case 'h':
            _usage();
            exit(0);
        default:
            printf("Unknown option '%c'\n", (char)opt);
            exit(1);
        }
    }

#if AP_SIM_ENABLED
    // the simulated sensors need the simulator before setup() runs, as
    // in AP_HAL_ChibiOS
    AP::sitl()->init();
    // take RC input over UDP on SITL's port
    AP::sitl()->rcin_port = 5501;
#endif

    scheduler->init();
    gpio->init();
    rcout->init();
    rcin->init();
    serial(0)->begin(115200);
    analogin->init();
    utilInstance.init(argc+gopt.optind-1, &argv[gopt.optind-1]);

    // as on Linux, release the scheduler threads before setup(), so that
    // drivers and the serial ports run while setup() waits, eg. in a
    // configuration error loop
    scheduler->set_system_initialized();

    callbacks->setup();

    // only now, so that a hang before the main loop can still be stopped
    // by the default signal actions
    setup_signal_handlers();

    while (!_should_exit) {
        callbacks->loop();
    }

    // stop the outputs, then the scheduler threads
    rcout->force_safety_on();
    rcin->teardown();
    Scheduler::from(scheduler)->teardown();
}

static HAL_QNX hal_QNX;

const AP_HAL::HAL& AP_HAL::get_HAL() {
    return hal_QNX;
}

AP_HAL::HAL& AP_HAL::get_HAL_mutable() {
    return hal_QNX;
}

void HAL_QNX::setup_signal_handlers() const
{
    struct sigaction sa = { };

    sa.sa_flags = SA_NOCLDSTOP;
    sa.sa_handler = HAL_QNX::exit_signal_handler;
    sigaction(SIGTERM, &sa, NULL);
    sigaction(SIGINT, &sa, NULL);
}

void HAL_QNX::exit_signal_handler(int signum)
{
    hal_QNX._should_exit = true;
}

#endif
