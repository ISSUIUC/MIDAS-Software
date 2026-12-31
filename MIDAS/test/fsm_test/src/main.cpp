/**
 * FSM Simulation (C++ variant)
 * @author Michael Karpov (2026)
 * @brief A C++, SIL-based version of the FSM tester.
 */

#include <cstdio>
#include <cstring>
#include <string>

#include "csv.hpp"
#include "config_parser.h"
#include "fsm.h"
#include "pyro_eval.h"
#include "sensor_data.h"
#include "command_flags.h"
#include "gnc/ekf.cpp"

constexpr double spectral_density = 13.0; // copied from systems.cpp
constexpr int kalman_thread_sleep_ms = 50; // copied from systems.cpp

static void print_usage(const char* prog) {
    fprintf(stderr,
        "Usage: %s <input.csv> <output.csv>\n"
        "\n"
        "Input CSV format:\n"
        "  The file begins with optional #cfg: header lines, followed by data rows.\n"
        "  Lines not starting with '#' are parsed as CSV with these columns:\n"
        "    timestamp_ms, acceleration_g, altitude_m, vertical_speed_mps, vx_mps, tilt_deg\n"
        "    (vx_mps and tilt_deg are optional, default to 0)\n"
        "\n"
        "Configuration header (#cfg: lines):\n"
        "  #cfg:initial_state=<0-8>          Initial FSM state (default: 2 = ARMED)\n"
        "                                      0=SAFE 1=PYRO_TEST 2=ARMED 3=BOOST\n"
        "                                      4=COAST 5=APOGEE 6=DROGUE 7=MAIN 8=LANDED\n"
        "  #cfg:main_alt=<meters>            Main parachute deployment altitude\n"
        "  #cfg:cruise_lockout_en=<bool>     Enable cruise velocity lockout (true/false)\n"
        "  #cfg:pyro_fire_t=<ms>             Duration to keep pyro channel firing\n"
        "  #cfg:pyro_<0-3>=<fields>          Pyro channel config (comma-separated key=value):\n"
        "      enable=<bool>                   Enable this channel\n"
        "      fsm_trigger=<0-8>               FSM state that triggers firing\n"
        "      max_tilt=<deg>                  Max tilt angle for firing (-1 = disabled)\n"
        "      after_motor=<n>                 Fire after motor n (0 = any)\n"
        "      launch_t_gt=<sec>               Min time since launch (-1 = disabled)\n"
        "      launch_t_lt=<sec>               Max time since launch (-1 = disabled)\n"
        "      vx_min=<m/s>                    Min velocity (-1 = disabled)\n"
        "      vx_max=<m/s>                    Max velocity (-1 = disabled)\n"
        "      delay=<sec>                     Delay after trigger before firing\n"
        "\n"
        "Example:\n"
        "  #cfg:initial_state=2\n"
        "  #cfg:main_alt=800.0\n"
        "  #cfg:pyro_fire_t=10.0\n"
        "  #cfg:pyro_0=enable=true,fsm_trigger=6,max_tilt=-1,after_motor=0,launch_t_gt=-1,launch_t_lt=-1,vx_min=-1,vx_max=-1,delay=0\n"
        "  timestamp_ms,acceleration_g,altitude_m,vertical_speed_mps\n"
        "  0.000,1.000,100.000,0.0000\n"
        "  ...\n",
        prog);
}

static csv::CSVFormat make_csv_format(const char* path) {
    std::ifstream file(path);
    std::string line;
    int comment_lines = 0;
    while (std::getline(file, line) && !line.empty() && line[0] == '#') {
        comment_lines++;
    }

    csv::CSVFormat format;
    format.delimiter(',').header_row(comment_lines);  // header_row is 0-indexed
    return format;
}

bool init_ekf(const char* input_path) {
    constexpr int BARO_SAMPLES = 30;

    float altitude_sum = 0;
    int samples = 0;
    GPS gps;

    csv::CSVReader reader(input_path, make_csv_format(input_path));

    for (csv::CSVRow& row : reader) {
        altitude_sum += row["b_altitude_m"].get<double>();
        samples++;

        // first valid fix becomes the GPS reference point
        if (gps.latitude == 0 && row["gps_fix_type"].get<double>() != 0) {
            gps.latitude = (int32_t)row["latitude"].get<double>();
            gps.longitude = (int32_t)row["longitude"].get<double>();
            gps.altitude = row["gps_altitude_m"].get<double>();
            gps.fix_type = (uint16_t)row["gps_fix_type"].get<double>();
        }

        if (samples == BARO_SAMPLES) break;
    }

    if (samples == 0) return false;

    RocketSystems* rocket_systems = new RocketSystems();
    ekf.initialize(rocket_systems);
    delete(rocket_systems);

    ekf.reference_GPS(gps, STATE_ARMED);
    
    KalmanState initial_kalman_state = {
        .state_est_pos_x = altitude_sum / samples,
        .state_est_vel_x = 0.0f,
        .state_est_accel_x = 0.0f,
        .state_est_pos_y = 0.0f,
        .state_est_vel_y = 0.0f,
        .state_est_accel_y = 0.0f,
        .state_est_pos_z = 0.0f,
        .state_est_vel_z = 0.0f,
        .state_est_accel_z = 0.0f
    };

    ekf.setState(initial_kalman_state);

    KalmanData initial_state = ekf.getState();
    fprintf(stderr, "GPS reference point: lat=%.7f, lon=%.7f, alt=%.3f\n",
            gps.latitude / 1e7, gps.longitude / 1e7, gps.altitude);
    fprintf(stderr, "EKF initialized: altitude=%.3f, vx=%.3f, vy=%.3f, vz=%.3f\n",
           initial_state.position.px, initial_state.velocity.vx, initial_state.velocity.vy, initial_state.velocity.vz);
    return true;
}

int main(int argc, char** argv) {
    if (argc < 3 || (argc >= 2 && (strcmp(argv[1], "--help") == 0 || strcmp(argv[1], "-h") == 0))) {
        print_usage(argv[0]);
        return (argc < 3) ? 1 : 0;
    }

    const char* input_path = argv[1];
    const char* output_path = argv[2];

    //parse the config first
    FILE* cfg_fp = fopen(input_path, "r");
    if (!cfg_fp) {
        fprintf(stderr, "Cannot open csv: %s\n", input_path);
        return 1;
    }
    SimConfig sim = parse_config_lines(cfg_fp);
    fclose(cfg_fp);

    //set up fsm configuration
    FSM fsm;
    if (!fsm.set_cfg(sim.fsm_config)) {
        fprintf(stderr, "FSM configuration CRC mismatch\n");
        return 1;
    }

    FSMData state_data = {};
    state_data.state = sim.initial_state;
    state_data.current_motor = 0;

    CommandFlags commands = {};
    KalmanData kf_data= {};
    PyroEvalState pyro_state = {};
    FSMState prev_state = sim.initial_state;

    // write to csv
    FILE* out_fp = fopen(output_path, "w");
    if (!out_fp) {
        fprintf(stderr, "Cannot open output: %s\n", output_path);
        return 1;
    }

    fprintf(out_fp, "timestamp_ms,state,acceleration_g,altitude_m,vertical_speed_mps,vx_mps,tilt_deg,cruise_lockout");
    for (int i = 0; i < MIDAS_NUM_PYROS; i++) {
        fprintf(out_fp, ",pyro_%d_triggered,pyro_%d_firing,pyro_%d_consumed", i, i, i);
    }
    fprintf(out_fp, ",b_altitude_m,gps_altitude_m");
    fprintf(out_fp, "\n");

    if (!init_ekf(input_path)) {
        fprintf(stderr, "Failed to initialize the EKF: %s\n", input_path);
        fclose(out_fp);
        return 1;
    }

    // read the actual data
    csv::CSVReader reader(input_path, make_csv_format(input_path));

    int last_timestamp = 0.0;
    for (csv::CSVRow& row : reader) {
        int timestamp_ms = row["timestamp_ms"].get<int>();
        // thread sleep of Kalman in systems.cpp
        if (timestamp_ms - last_timestamp < kalman_thread_sleep_ms) {
            continue;
        }
        double accel_x_g = row["accel_x_g"].get<double>();
        double accel_y_g = row["accel_y_g"].get<double>();
        double accel_z_g = row["accel_z_g"].get<double>();
        double b_altitude_m = row["b_altitude_m"].get<double>();
        double gps_altitude_m = row["gps_altitude_m"].get<double>();
        double latitude = row["latitude"].get<double>();
        double longitude = row["longitude"].get<double>();
        double gps_fix_type = row["gps_fix_type"].get<double>();
        double tilt_deg = 0.0;
        try { tilt_deg = row["tilt_deg"].get<double>(); } catch (...) {}

        // kalman fix for time 
        float dt = (timestamp_ms - last_timestamp) / 1000.0f;
        last_timestamp = timestamp_ms;

        Barometer barometer(0.0, 0, (float)b_altitude_m);

        Acceleration acceleration = {
            .ax = (float)accel_x_g,
            .ay = (float)accel_y_g,
            .az = (float)accel_z_g
        };

        // not used in Kalman
        AngularKalmanData orientation = {};

        FSMState FSM_state = state_data.state;

        GPS gps = {
            .latitude = (int32_t)latitude,
            .longitude = (int32_t)longitude,
            .altitude = (float)gps_altitude_m,
            .fix_type = (uint16_t)gps_fix_type
        };
        
        ekf.tick(dt, spectral_density, barometer, acceleration, orientation, FSM_state, gps);
        kf_data = ekf.getState();

        StateEstimate estimate(b_altitude_m, accel_x_g, 0.0, kf_data.velocity.vx);
        // StateEstimate estimate(kf_data.position.px, accel_x_g, 0.0, kf_data.velocity.vx);


        KalmanStateEstimate kalman_state(kf_data.position.px,kf_data.velocity.vx);
        
        FSMTickData tick_data = {
            .cur_state = state_data,
            .commands = commands,
            .state_estimate = estimate,
            .kalman_state = kalman_state,
            .fsm_config = sim.fsm_config,
            .cur_time = (double)timestamp_ms
        };

        fsm.tick_fsm(tick_data);

        float time_since_launch = (float)(timestamp_ms - fsm.get_launch_time());
        PyroEvalResult pyro_result = {};

        if (sim.fsm_config.crc32 != FSM_CRC_FAIL_STATE &&
            state_data.state != STATE_SAFE &&
            state_data.state != STATE_ARMED &&
            state_data.state != STATE_PYRO_TEST) {

            pyro_result = pyro_eval(
                sim.fsm_config, state_data, tilt_deg,
                time_since_launch, kf_data.velocity.vx,
                timestamp_ms, pyro_state
            );
        }

        // cruise lockout: enabled in config AND vx exceeds threshold
        bool cruise_lockout = sim.fsm_config.thresholds.cruise_lockout_en &&
                              (kalman_state.vertical_speed  > fsms_cruise_lockout_spd);

        // write line
        fprintf(out_fp, "%d,%d,%.6f,%.3f,%.4f,%.4f,%.4f,%d",
                timestamp_ms, (int)state_data.state,
                accel_x_g, kf_data.position.px, kf_data.velocity.vx, kf_data.velocity.vx, tilt_deg,
                cruise_lockout ? 1 : 0);
        for (int i = 0; i < MIDAS_NUM_PYROS; i++) {
            fprintf(out_fp, ",%d,%d,%d",
                    pyro_result.event_triggered[i] ? 1 : 0,
                    pyro_result.channel_firing[i] ? 1 : 0,
                    pyro_result.event_consumed[i] ? 1 : 0);
        }
        fprintf(out_fp, ",%.3f,%.3f", b_altitude_m, gps_altitude_m);
        fprintf(out_fp, "\n");
    }

    fclose(out_fp);
    printf("Output written to %s\n", output_path);
    return 0;
}
