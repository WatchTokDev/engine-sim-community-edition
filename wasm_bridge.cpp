#include <emscripten/emscripten.h>
#include <vector>
#include <string>
#include <cmath>
#include <cstdint>
#include <fstream>

#include "engine_sim.h"
#include "piston_engine_simulator.h"
#include "engine.h"
#include "vehicle.h"
#include "transmission.h"
#include "compiler.h"

static Simulator *g_sim = nullptr;
static float g_throttle = 0.0f;
static bool g_ignition = true;
static bool g_starter = false;
static std::vector<int16_t> g_audio_i16;

extern "C" {

EMSCRIPTEN_KEEPALIVE
int init_engine_sim(int sampleRate) {
    if (g_sim != nullptr) {
        g_sim->destroy();
        delete g_sim;
        g_sim = nullptr;
    }

    auto *sim = new PistonEngineSimulator();
    Simulator::Parameters params;
    sim->initialize(params);
    sim->setSimulationFrequency(4000.0);

    g_sim = sim;
    return 1;
}

// Loads a .mr engine script text by writing it to Emscripten's virtual filesystem
EMSCRIPTEN_KEEPALIVE
int load_mr_script(const char *scriptText) {
    if (!g_sim || !scriptText) return 0;

    // Save script to virtual file
    const char *path = "/active_engine.mr";
    {
        std::ofstream out(path);
        if (!out.is_open()) return -1;
        out << scriptText;
    }

    es_script::Compiler compiler;
    compiler.initialize();

    const bool compiled = compiler.compile(path);
    if (!compiled) {
        compiler.destroy();
        return -2; // Syntax / compile error in .mr script
    }

    es_script::Compiler::Output output = compiler.execute();
    if (output.engine == nullptr) {
        compiler.destroy();
        return -3; // No engine defined in script
    }

    g_sim->loadSimulation(output.engine, output.vehicle, output.transmission);
    compiler.destroy();
    return 1;
}

EMSCRIPTEN_KEEPALIVE
void set_controls(int ignition, int starter, float throttle) {
    g_ignition = (ignition != 0);
    g_starter = (starter != 0);
    g_throttle = throttle;

    if (g_sim && g_sim->getEngine()) {
        g_sim->getEngine()->getIgnitionModule()->setEnabled(g_ignition);
        g_sim->getEngine()->setThrottle(static_cast<double>(g_throttle));
        if (g_sim->getEngine()->getStarterMotor()) {
            g_sim->getEngine()->getStarterMotor()->m_enabled = g_starter;
        }
    }
}

EMSCRIPTEN_KEEPALIVE
float get_rpm() {
    if (!g_sim || !g_sim->getEngine()) return 0.0f;
    return static_cast<float>(g_sim->getEngine()->getRpm());
}

EMSCRIPTEN_KEEPALIVE
void step_simulation(float dt) {
    if (!g_sim) return;
    g_sim->startFrame(dt);
    while (g_sim->simulateStep()) {
        // Physics step runs internally
    }
    g_sim->endFrame();
}

EMSCRIPTEN_KEEPALIVE
int read_audio(float *outBuffer, int numSamples) {
    if (!g_sim) {
        for (int i = 0; i < numSamples; ++i) outBuffer[i] = 0.0f;
        return 0;
    }

    if (static_cast<int>(g_audio_i16.size()) < numSamples) {
        g_audio_i16.resize(numSamples);
    }

    int count = g_sim->readAudioOutput(numSamples, g_audio_i16.data());
    for (int i = 0; i < count; ++i) {
        outBuffer[i] = static_cast<float>(g_audio_i16[i]) / 32768.0f;
    }
    for (int i = count; i < numSamples; ++i) {
        outBuffer[i] = 0.0f;
    }
    return count;
}

} // extern "C"
