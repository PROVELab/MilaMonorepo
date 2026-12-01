#include "sensorFusion/FakeSources.hpp"
#include "sensorFusion/Pipeline.hpp"

#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <pthread.h>
#include <thread>

// Runs the fusion threads on fake sensors and prints pipeline health once a second.
// Usage: fusion_threads_demo [--duration SECONDS]
// Runs until Ctrl+C, or for the given time.
int main(int argc, char** argv) {
    double durationSeconds = 0;
    for (int i = 1; i + 1 < argc; ++i) {
        if (std::strcmp(argv[i], "--duration") == 0) {
            durationSeconds = std::atof(argv[i + 1]);
        }
    }

    // Block Ctrl+C / SIGTERM in every thread and receive them on one thread with sigwait.
    // A signal handler can't safely lock mutexes or notify condition variables, sigwait can.
    // Must happen before any thread starts, so they all inherit the blocked mask.
    sigset_t signals;
    sigemptyset(&signals);
    sigaddset(&signals, SIGINT);
    sigaddset(&signals, SIGTERM);
    // Shells start background jobs with SIGINT ignored, and an ignored signal is thrown away
    // instead of reaching sigwait. Reset to default; it's blocked, so it never actually kills us.
    std::signal(SIGINT, SIG_DFL);
    std::signal(SIGTERM, SIG_DFL);
    pthread_sigmask(SIG_BLOCK, &signals, nullptr);

    // Fake sensors until the ROS2 bridge and camera shared memory land
    FakeLidarSource lidar;
    FakeCameraSource camera;
    LoggingSink sink;
    Pipeline pipeline(lidar, camera, sink);

    std::thread signalThread([&] {
        int signal = 0;
        sigwait(&signals, &signal);
        pipeline.buffers().shutdown(); // Wakes everything; main joins below
    });

    pipeline.start();
    std::printf("Fusion threads running%s\n", durationSeconds > 0 ? "" : ", Ctrl+C to stop");
    if (durationSeconds > 0) {
        pipeline.buffers().stop.sleepFor(std::chrono::duration<double>(durationSeconds));
    } else {
        // Sleeps until the signal thread requests a stop
        pipeline.buffers().stop.sleepFor(std::chrono::hours(24 * 365));
    }
    pipeline.stop();

    // If we stopped for any reason other than a signal, release the signal thread too
    pthread_kill(signalThread.native_handle(), SIGTERM);
    signalThread.join();
    std::printf("Fusion threads stopped\n");
    return 0;
}
