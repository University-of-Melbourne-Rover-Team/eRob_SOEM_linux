#include "ipc.h"

#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <poll.h>
#include <pthread.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

#include "ethercat.pb.h"

#include "config.h"
#include "ecat_rt.h"
#include "utils.h"

namespace {

pthread_t ipc_thread;
int sock_fd = -1;
sockaddr_un status_addr = {};

sockaddr_un make_addr(const char *path) {
    sockaddr_un addr = {};
    addr.sun_family = AF_UNIX;
    strncpy(addr.sun_path, path, sizeof(addr.sun_path) - 1);
    return addr;
}


/*
 * Binds the socket the rover sends commands to
 */
bool bind_command_socket() {

    //make the dir and chmod it for use
    mkdir(config::SOCKET_DIR, 0777);
    chmod(config::SOCKET_DIR, 0777);

    //remove residual fds for the socket
    unlink(config::COMMAND_SOCKET_PATH);

    //bind to the socket
    sock_fd = socket(AF_UNIX, SOCK_DGRAM, 0);
    const sockaddr_un command_addr = make_addr(config::COMMAND_SOCKET_PATH);
    if (sock_fd < 0 || bind(sock_fd, (const sockaddr *)&command_addr, sizeof(command_addr)) != 0) {
        printf("ERROR: Could not bind %s: %s\n", config::COMMAND_SOCKET_PATH, strerror(errno));
        return false;
    }
    chmod(config::COMMAND_SOCKET_PATH, 0666);

    status_addr = make_addr(config::STATUS_SOCKET_PATH);
    printf("LOG: Listening for rover commands on %s\n", config::COMMAND_SOCKET_PATH);
    return true;
}


/**
 * @brief Parse the targets in a MotorCommand to the RT thread
 * 
 * @param buf Command buffer from socket 
 * @param len Length of command
 */
void handle_command(const uint8_t *buf, ssize_t len) {
    ethercat::MotorCommand command;
    if (!command.ParseFromArray(buf, (int)len)) {
        // NB: Can remove after testing if printing too much
        printf("WARNING: received an invalid MotorCommand\n");
        return;
    }
     
    for (const ethercat::MotorTarget &target : command.targets()) {
        if (!std::isfinite(target.position_deg())) {
            continue;
        }
        if (!ecat_rt_set_goal((int)target.slave_index(), angle2count(target.position_deg()))) {
            // slave out of range or not CSP (any required logging can go here during testing)
        }
    }
}

/**
 * @brief Builds proto for position and velocity for each motor then sends over the rover socket
 * 
 */
void send_status() {
    ethercat::MasterStatus status;
    for (int slave = 1; slave <= config::NUM_MOTORS; slave++) {
        int32_t position, velocity;
        if (!ecat_rt_motor_state(slave, &position, &velocity)) {
            continue;
        }
        ethercat::MotorStatus *motor = status.add_motors();
        motor->set_slave_index(slave);
        motor->set_position_deg(count2angle(position));
        motor->set_velocity_deg_s(count2angle(velocity));
    }

    std::string bytes;
    status.SerializeToString(&bytes);
    if (sendto(sock_fd, bytes.data(), bytes.size(), MSG_DONTWAIT,
               (const sockaddr *)&status_addr, sizeof(status_addr)) < 0) {
        // Can do any error handling here if required
    }
}



/*
 * IPC thread
 */
void *ipc_loop(void *) {
    using clock = std::chrono::steady_clock;

    //period to send status messages
    const auto period = std::chrono::milliseconds(config::STATUS_PERIOD_MS);

    auto next_status = clock::now();
    uint8_t buf[2048];

    while (true) {
        const auto now = clock::now();
        if (now >= next_status) {
            send_status();
            next_status = now + period;
        }

        // wait for a command until the next status is due
        const auto remaining = std::chrono::ceil<std::chrono::milliseconds>(next_status - now);
        const int timeout_ms = (int)remaining.count();
        pollfd pfd = {sock_fd, POLLIN, 0};
        if (poll(&pfd, 1, timeout_ms) <= 0) {
            continue;
        }

        //handle every queued command
        ssize_t len;
        while ((len = recv(sock_fd, buf, sizeof(buf), MSG_DONTWAIT)) >= 0) {
            handle_command(buf, len);
        }
    }
    return nullptr;
}

}


bool ipc_start() {
    if (!bind_command_socket()) {
        return false;
    }

    //TODO: mayeb changes these params
    if (pthread_create(&ipc_thread, nullptr, ipc_loop, nullptr) != 0) {
        printf("Error: Could not create IPC thread\n");
        return false;
    }

    pthread_setname_np(ipc_thread, "ecat_ipc");
    printf("LOG: strated th thread\n");
    return true;
}
