// Copyright 2026, Yang Luo
// SPDX-License-Identifier: GPL-3.0-or-later
#include "rocos_mujoco/mujoco_simulator.hpp"
#include "rocos_mujoco/shared_memory_config.hpp"

#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <limits>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

namespace rocos_mujoco {
struct SimulatorTestAccess {
    static int32_t position(const MujocoSimulator& sim, double q, double ratio,
                            int32_t offset) {
        return sim.unitToCnt(q, 156455.678, ratio, offset, true);
    }
    static void Apply(MujocoSimulator& sim) {
        sim.readCommands();
        sim.applyControl();
    }
    static mjData* Data(MujocoSimulator& sim) { return sim.d_; }
    static const mjModel* Model(const MujocoSimulator& sim) { return sim.m_; }
    static void Publish(MujocoSimulator& sim) { sim.writeSensorData(); }
};
}

namespace {

void Check(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

class Fixture {
 public:
    Fixture() {
        char path[] = "/tmp/rocos-mujoco-shm-XXXXXX";
        char* directory = mkdtemp(path);
        Check(directory != nullptr, "mkdtemp");
        directory_ = directory;
        model = directory_ + "/model.xml";
        hardware = directory_ + "/hardware.yaml";
        std::ofstream(model) << R"(<mujoco><worldbody><body>
          <joint name="joint" type="hinge" axis="0 0 1"/>
          <geom type="sphere" size="0.1" mass="1"/>
          </body></worldbody><actuator><position joint="joint"/>
          </actuator></mujoco>)";
    }
    ~Fixture() { std::filesystem::remove_all(directory_); }

    void WriteHardware(const std::string& content) {
        std::ofstream(hardware) << content;
    }

    std::string model;
    std::string hardware;

 private:
    std::string directory_;
};

// Fork before the simulator creates its worker. Pipes serialize PDO exchanges,
// so this test does not imply a whole-frame atomicity guarantee for production.
class SimulatorProcess {
 public:
    SimulatorProcess(const Fixture& fixture, int id) {
        int commands[2];
        int replies[2];
        Check(pipe(commands) == 0 && pipe(replies) == 0, "pipe");
        pid_ = fork();
        Check(pid_ >= 0, "fork");
        if (pid_ == 0) {
            close(commands[1]);
            close(replies[0]);
            int result = 0;
            try {
                rocos_mujoco::MujocoSimulator simulator(
                    fixture.model, fixture.hardware, id);
                Check(simulator.initialize(), "child initialize");
                char response = 'r';
                Check(write(replies[1], &response, 1) == 1, "child ready");
                char command;
                while (read(commands[0], &command, 1) == 1 && command == 's') {
                    simulator.step();
                    Check(write(replies[1], &response, 1) == 1, "child step");
                }
            } catch (const std::exception& error) {
                std::cerr << error.what() << '\n';
                result = 1;
            }
            // The child's simulator is destroyed, including its IPC owner.
            _exit(result);
        }
        close(commands[0]);
        close(replies[1]);
        command_fd_ = commands[1];
        reply_fd_ = replies[0];
    }

    ~SimulatorProcess() {
        // EOF requests a clean shutdown even when a parent assertion fails.
        if (command_fd_ >= 0) close(command_fd_);
        if (reply_fd_ >= 0) close(reply_fd_);
        if (pid_ > 0) waitpid(pid_, nullptr, 0);
    }

    void WaitReady() {
        char reply;
        Check(read(reply_fd_, &reply, 1) == 1, "simulator ready/step reply");
    }

    void Step() {
        const char command = 's';
        Check(write(command_fd_, &command, 1) == 1, "request step");
        WaitReady();
    }

    void Stop() {
        close(command_fd_);
        command_fd_ = -1;
        int status;
        Check(waitpid(pid_, &status, 0) == pid_, "waitpid");
        pid_ = -1;
        Check(WIFEXITED(status) && WEXITSTATUS(status) == 0, "child exit");
    }

 private:
    pid_t pid_ = -1;
    int command_fd_ = -1;
    int reply_fd_ = -1;
};

void TestInterop(Fixture& fixture, int id) {
    fixture.WriteHardware("hardware:\n  - type: driver\n    id: 17\n"
                          "    joint_name: joint\n    transform: {pos_per_unit: 1.0}\n"
                          "    inputs: {}\n    outputs: {}\n");
    SimulatorProcess simulator(fixture, id);
    simulator.WaitReady();
    rocos::SharedMemoryConfig client(id);
    Check(client.connect(), "v2 client connect");
    Check(client.header->abi_version == 2 &&
          std::memcmp(client.header->magic, "ROCOSHM2", 8) == 0, "v2 header");
    Check(client.header->input_bytes == 30 && client.header->output_bytes == 17,
          "existing packed PDO layout");
    const auto& bus = *client.ecatBus;
    Check(std::string(bus.ecm_version) == ROCOS_MUJOCO_VERSION_FULL, "product version");
    Check(bus.backend_type == 0 && bus.state_control_supported == 0 &&
          bus.supported_cmds == (1u << rocos::CMD_RESET_STATS), "sim capabilities");
    Check(bus.slave_num == 1 && bus.slaves[0].id == 17, "slave index vs id");
    Check(bus.slaves[0].info_valid == 0 && bus.slaves[0].identity_source == 0 &&
          rocos::atomicLoad(bus.slaves[0].runtime_valid) == 3, "virtual slave validity");
    Check(rocos::atomicLoad(bus.status_valid) == 1 &&
          rocos::atomicLoad(bus.connected_slave_num) == 1 &&
          rocos::atomicLoad(bus.dc_metric_kind) == 0, "no physical diagnostics");

    rocos::SharedMemoryConfig duplicate(id);
    Check(!duplicate.createSharedMemory(), "reject second owner");
    rocos::SharedMemoryConfig monitor(id);
    Check(monitor.connect(true) && !monitor.waitForSignal(), "read-only monitor");

    // Target position is at byte 3, deliberately unaligned.
    client.setSlaveOutputVarValueByName<int32_t>(0, "Target position", 123);
    client.setSlaveOutputVarValueByName<int8_t>(0, "Modes of operation", 8);
    client.setSlaveOutputVarValueByName<uint16_t>(0, "Controlword", 6);
    simulator.Step();
    Check(client.waitForSignal(), "cycle notification");
    Check((client.getSlaveInputVarValueByName<uint16_t>(0, "Statusword") & 0x6f)
              == 0x21, "control word consumed");
    const auto wall_us = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    Check(std::abs(wall_us - client.getTimestamp()) < 5000000, "Unix timestamp");
    const uint64_t heartbeat = rocos::atomicLoad(bus.heartbeat_mono_ns);
    Check(heartbeat > 0 && rocos::monotonicNs() - heartbeat < 5000000000ULL,
          "monotonic heartbeat");
    simulator.Step();
    Check(client.getBusCurrentCycleTime() > 0, "cycle statistics");

    rocos::AsyncCommandBox request, response;
    request.cmd_type = rocos::CMD_SDO_READ;
    request.target_slave = 0;
    request.data_size = 4;
    Check(client.executeCommand(request, response) == rocos::UNSUPPORTED &&
          response.status == rocos::BOX_FAILED && response.data_size == 0,
          "unsupported SDO completes without a cycle");

    request = rocos::AsyncCommandBox{};
    request.cmd_type = rocos::CMD_RESET_STATS;
    // The client stops waiting locally, but the original reset stays in flight.
    Check(client.executeCommand(request, response, 10) == rocos::OUTCOME_UNKNOWN,
          "paused simulator cannot acknowledge reset");
    Check(!rocos::terminalStatus(response.status), "local timeout is not terminal");
    Check(client.executeCommand(request, response) == rocos::BUSY, "no overwrite");
    int32_t result = rocos::BUSY;
    bool saw_cleared_stats = false;
    const uint64_t end = rocos::monotonicNs() + 2000000000ULL;
    while (result == rocos::BUSY && rocos::monotonicNs() < end) {
        simulator.Step();
        saw_cleared_stats = saw_cleared_stats ||
            (client.getBusMinCycleTime() == 0 && client.getBusMaxCycleTime() == 0 &&
             client.getBusAvgCycleTime() == 0 && client.getBusCurrentCycleTime() == 0);
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        result = client.pollCommand(response);
    }
    Check(result == rocos::RESULT_OK && response.status == rocos::BOX_SUCCESS,
          "reset acknowledged after cycle boundary");
    Check(saw_cleared_stats, "statistics cleared before reset success");
    monitor.disconnect();
    client.disconnect();
    simulator.Stop();
    rocos::SharedMemoryConfig stopped(id);
    Check(!stopped.connect(), "owner removed IPC resources");
}


void TestTransform(Fixture& fixture, int id) {
    using Access = rocos_mujoco::SimulatorTestAccess;
    for (const std::string source : {"load_torque", "secondary_position", "sensor_calibrated"}) {
        const bool calibrated = source == "sensor_calibrated";
        fixture.WriteHardware(
            "hardware:\n  - type: driver\n    id: 0\n    joint_name: joint\n"
            "    torque_source: " + (calibrated ? std::string("secondary_position") : source) +
            "\n    transform:\n      pos_per_unit: 156455.678\n"
            "      vel_per_unit: 1000\n      ratio: -2\n      offset_pos_cnt: 123\n"
            "      torque_per_unit: 4\n      load_torque_per_unit: -8\n" +
            (calibrated ? "      sensor_torque: {offset_mv: 2496, nm_per_mv: -0.05}\n" : "") +
            "    inputs: {}\n    outputs: {}\n");
        rocos_mujoco::MujocoSimulator sim(fixture.model, fixture.hardware, id, 1000);
        Check(sim.initialize(), "new transform configuration accepted");
        Check(std::abs(Access::Model(sim)->opt.timestep - 0.001) < 1e-12,
              "physics timestep aligned to 1000 us PDO cycle");
        rocos::SharedMemoryConfig client(id);
        Check(client.connect(), "transform test client connect");
        auto* d = Access::Data(sim);
        const double scale = 156455.678 * -2;
        const int32_t target = static_cast<int32_t>(std::round(0.25 * scale)) + 123;
        client.setSlaveOutputVarValueByName<int32_t>(0, "Target position", target);
        client.setSlaveOutputVarValueByName<int8_t>(0, "Modes of operation", 8);
        for (uint16_t cw : {6, 7, 15}) {
            client.setSlaveOutputVarValueByName<uint16_t>(0, "Controlword", cw);
            Access::Apply(sim);
        }
        Check(std::abs(d->ctrl[0] - (target - 123) / scale) < 1e-12,
              "CSP counts decode using position scale and offset");
        d->qpos[0] = 0.25;
        d->qvel[0] = 0.5;
        client.setSlaveOutputVarValueByName<int8_t>(0, "Modes of operation", 9);
        client.setSlaveOutputVarValueByName<int32_t>(0, "Target velocity", -1500);
        Access::Apply(sim);
        Check(std::abs(d->qfrc_applied[0] - 25.0) < 1e-12,
              "CSV decodes independent velocity scale without position offset");
        client.setSlaveOutputVarValueByName<int8_t>(0, "Modes of operation", 10);
        client.setSlaveOutputVarValueByName<int16_t>(0, "Target torque", 12);
        Access::Apply(sim);
        Check(std::abs(d->qfrc_applied[0] - 3.0) < 1e-12, "CST torque scale");
        d->qfrc_actuator[0] = 2.0;  // Sum with directly applied 3 Nm.
        Access::Publish(sim);
        Check(client.getSlaveInputVarValueByName<int32_t>(0, "Position actual value") == target,
              "position feedback round trips high-resolution counts");
        Check(client.getSlaveInputVarValueByName<int32_t>(0, "Velocity actual value") == -1000,
              "velocity feedback uses velocity scale, not encoder offset");
        Check(client.getSlaveInputVarValueByName<int16_t>(0, "Torque actual value") == 20,
              "drive torque feedback scale");
        Check(client.getSlaveInputVarValueByName<int16_t>(0, "Analog Input 1") == -40,
              "independent load torque feedback scale");
        const int32_t secondary = calibrated ? 2396 : source == "secondary_position" ? -40 : target;
        Check(client.getSlaveInputVarValueByName<int32_t>(0, "Auxiliary position actual value") ==
                  secondary, "secondary position or torque sensor feedback");
        d->qfrc_applied[0] = 100000.0;
        Access::Publish(sim);
        Check(client.getSlaveInputVarValueByName<int16_t>(0, "Torque actual value") == 32767,
              "torque overflow saturates instead of wrapping");
        Check(client.getSlaveInputVarValueByName<int16_t>(0, "Analog Input 1") == -32768,
              "negative load torque overflow saturates");
    }

    // A positive high-resolution Talon axis: 3 raw counts must not become 3 rad.
    fixture.WriteHardware("hardware:\n  - type: driver\n    id: 0\n    joint_name: joint\n"
                          "    transform: {pos_per_unit: 156455.678}\n"
                          "    inputs: {}\n    outputs: {}\n");
    rocos_mujoco::MujocoSimulator sim(fixture.model, fixture.hardware, id, 1000);
    Check(sim.initialize(), "Talon-scale fixture");
    rocos::SharedMemoryConfig client(id);
    Check(client.connect(), "Talon scale client");
    client.setSlaveOutputVarValueByName<int32_t>(0, "Target position", 3);
    client.setSlaveOutputVarValueByName<int8_t>(0, "Modes of operation", 8);
    for (uint16_t cw : {6, 7, 15}) {
        client.setSlaveOutputVarValueByName<uint16_t>(0, "Controlword", cw);
        Access::Apply(sim);
    }
    Check(std::abs(Access::Data(sim)->ctrl[0] - 3.0 / 156455.678) < 1e-12,
          "regression: 3 counts are approximately 19 microradians, not 3 radians");
    Access::Data(sim)->qvel[0] = 0.1;
    Access::Publish(sim);
    Check(client.getSlaveInputVarValueByName<int32_t>(0, "Velocity actual value") == 15646,
          "velocity scale defaults to position scale");
}

void TestInvalidTransforms(Fixture& fixture, int id) {
    for (const char* transform : {
             "", "    transform: {}\n",
             "    transform: {cnt_per_unit: 156455.678}\n",
             "    transform: {cnt_per_unit: 156455.678, pos_per_unit: 156455.678}\n",
             "    transform: {pos_per_unit: 156455.678, vel_per_unity: 1000}\n",
             "    transform: {pos_per_unit: 0}\n",
             "    transform: {pos_per_unit: .nan}\n",
             "    transform: {pos_per_unit: 1, vel_per_unit: .inf}\n",
             "    transform: {pos_per_unit: 1, ratio: 0}\n",
             "    transform: {pos_per_unit: 1, torque_per_unit: 0}\n",
             "    transform: {pos_per_unit: 1, load_torque_per_unit: 0}\n",
             "    transform: {pos_per_unit: 1e308, ratio: 1e308}\n",
             "    transform: {pos_per_unit: 1, pos_per_unit: 2}\n",
             "    transform: {pos_per_unit: 1, sensor_torque: {offset_mv: 0, nm_per_mv: 0}}\n"}) {
        fixture.WriteHardware(std::string("hardware:\n  - type: driver\n    id: 0\n"
                                         "    joint_name: joint\n") + transform +
                              "    inputs: {}\n    outputs: {}\n");
        rocos_mujoco::MujocoSimulator sim(fixture.model, fixture.hardware, id);
        Check(!sim.initialize(), "invalid/ambiguous unit config must fail at startup");
        rocos::SharedMemoryConfig monitor(id);
        Check(!monitor.connect(true), "invalid units must not publish shared memory");
    }
}

void TestTalonModel(const char* path) {
    char error[1000] = {};
    mjModel* m = mj_loadXML(path, nullptr, error, sizeof(error));
    Check(m != nullptr, error);
    mjData* d = mj_makeData(m);
    Check(d != nullptr, "allocate Talon model");
    try {
        Check(m->nq == 7 && m->nu == 7 && m->ngeom == 17, "Talon model geometry");
        Check(std::abs(m->opt.timestep - 0.001) < 1e-12, "Talon model timestep");
        const double limits[7][2] = {{-2.84, 2.84}, {-2.22, 2.22}, {-2.84, 2.84},
                                     {-2.23, 2.23}, {-2.71, 2.71}, {-2.11, 2.11},
                                     {-2.84, 3.14}};
        for (int i = 0; i < 7; ++i) {
            const auto name = "joint_" + std::to_string(i + 1);
            const int j = mj_name2id(m, mjOBJ_JOINT, name.c_str());
            Check(j >= 0 && m->jnt_limited[j] && m->actuator_ctrllimited[i],
                  "joint and actuator limits enabled");
            for (int k = 0; k < 2; ++k) {
                Check(std::abs(m->jnt_range[2*j+k] - limits[i][k]) < 1e-9 &&
                      std::abs(m->actuator_ctrlrange[2*i+k] - limits[i][k]) < 1e-9,
                      "MJCF joint and actuator range equals canonical Talon limits");
            }
        }
        const int floor = mj_name2id(m, mjOBJ_GEOM, "floor");
        Check(floor >= 0, "floor collision geom");
        int num_collision = 0;
        for (int g = 0; g < m->ngeom; ++g) {
            if (m->geom_group[g] == 3) {
                Check(m->geom_contype[g] == 2 && m->geom_conaffinity[g] == 1,
                      "collision geom only contacts ground/environment");
                ++num_collision;
            } else if (m->geom_group[g] == 2) {
                Check(m->geom_contype[g] == 0 && m->geom_conaffinity[g] == 0,
                      "visual geoms do not collide");
            }
        }
        Check(num_collision == 8, "separate collision geom for every link");
        mj_forward(m, d);
        Check(d->ncon == 0, "home pose no spurious contact");
        for (double q : {-2.22, 2.22}) {
            d->qpos[1] = q;
            mj_forward(m, d);
            Check(d->ncon > 0, "ground detects link contact at shoulder limit");
            for (int i = 0; i < d->ncon; ++i)
                Check(d->contact[i].geom[0] == floor || d->contact[i].geom[1] == floor,
                      "no unvalidated self collision");
        }
    } catch (...) {
        mj_deleteData(d); mj_deleteModel(m); throw;
    }
    mj_deleteData(d); mj_deleteModel(m);
}


// Exercise the real Talon dynamics and raw shared memory together. The sim
// below is an isolated, in-process test instance, not the live controller.
void TestTalonCsp(const char* model, const char* hardware, int id) {
    using Access = rocos_mujoco::SimulatorTestAccess;
    rocos_mujoco::MujocoSimulator sim(model, hardware, id, 1000);
    Check(sim.initialize(), "Talon simulation initialization");
    rocos::SharedMemoryConfig client(id);
    Check(client.connect(), "Talon test client");
    for (uint16_t cw : {6, 7, 15}) {
        for (int i = 0; i < 7; ++i) {
            client.setSlaveOutputVarValueByName<int32_t>(i, "Target Position", 0);
            client.setSlaveOutputVarValueByName<int8_t>(i, "Mode of operation", 8);
            client.setSlaveOutputVarValueByName<uint16_t>(i, "Control word", cw);
        }
        sim.step();
    }
    const double scale = 156455.678;
    for (const int32_t target : {3, 15646, -15646, 0}) {
        client.setSlaveOutputVarValueByName<int32_t>(1, "Target Position", target);
        for (int i = 0; i < 2000; ++i) sim.step();
        const double q = Access::Data(sim)->qpos[1];
        const int32_t count = client.getSlaveInputVarValueByName<int32_t>(
            1, "Position actual value");
        Check(std::abs(q - target / scale) < 0.0001, "Talon shoulder tracks actual radian target");
        Check(std::abs(count - target) <= 2, "Talon PDO feedback tracks target counts");
        Check(std::abs(q - count / scale) <= 0.5 / scale + 1e-12,
              "Talon physical angle and controller feedback agree to encoder resolution");
        Check(Access::Data(sim)->ncon == 0, "small CSP motion has no spurious contacts");
    }
}

void TestCapacityAndEmptyPdos(Fixture& fixture, int id) {
    for (int count : {0, 50, 51}) {
        std::string config = count == 0 ? "hardware: []\n" : "hardware:\n";
        for (int i = 0; i < count; ++i) {
            config += "  - type: io\n    id: " + std::to_string(i) + "\n";
        }
        fixture.WriteHardware(config);
        rocos_mujoco::MujocoSimulator simulator(fixture.model, fixture.hardware, id);
        Check(simulator.initialize() == (count <= 50), "50-slave limit");
        if (count > 50) continue;
        rocos::SharedMemoryConfig monitor(id);
        Check(monitor.connect(true), "zero PDO connect");
        Check(monitor.header->input_bytes == 0 && monitor.header->output_bytes == 0 &&
              !monitor.pdInputPtr && !monitor.pdOutputPtr, "zero PDO mappings");
        simulator.step();
        Check(monitor.getSlaveNum() == count &&
              rocos::atomicLoad(monitor.ecatBus->heartbeat_mono_ns) > 0,
              "empty PDO bus still publishes heartbeat");
    }
}

}  // namespace

int main(int argc, char** argv) {
    try {
        rocos_mujoco::MujocoSimulator conversion("", "", 19000000 + getpid());
        for (double ratio : {-2.0, 0.5, 1.0}) {
            for (int count : {-122868, -1, 0, 1, 122868}) {
                const double q = count / (156455.678 * ratio);
                for (double direction : {-INFINITY, INFINITY}) {
                    Check(rocos_mujoco::SimulatorTestAccess::position(
                              conversion, std::nextafter(q, direction), ratio, 123) == count + 123,
                          "position feedback preserves nearest encoder count");
                }
            }
        }
        bool rejected = false;
        try { rocos_mujoco::SimulatorTestAccess::position(conversion, INFINITY, 1, 0); }
        catch (const std::out_of_range&) { rejected = true; }
        Check(rejected, "nonfinite encoder feedback rejected");
        Fixture fixture;
        const int id = 20000000 + getpid();
        TestInterop(fixture, id);
        TestTransform(fixture, id + 1000000);
        TestInvalidTransforms(fixture, id + 2000000);
        TestCapacityAndEmptyPdos(fixture, id + 3000000);
        if (argc > 1) TestTalonModel(argv[1]);
        if (argc > 2) TestTalonCsp(argv[1], argv[2], id + 4000000);
        std::cout << "MuJoCo/v2 client interoperation passed\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
