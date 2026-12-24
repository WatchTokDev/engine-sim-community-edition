#include <emscripten/emscripten.h>
#include <vector>
#include <string>
#include <cmath>

#include "engine_sim.h"
#include "piston_engine_simulator.h"
#include "engine.h"
#include "vehicle.h"
#include "transmission.h"
#include "compiler.h"

static EngineSim::Simulator *g_sim = nullptr;
static float g_throttle = 0.0f;
static bool g_ignition = true;
static bool g_starter = false;

extern "C" {

EMSCRIPTEN_KEEPALIVE
int init_engine_sim(int sampleRate) {
    if (g_sim != nullptr) {
        g_sim->destroy();
        delete g_sim;
        g_sim = nullptr;
    }

    auto *sim = new EngineSim::PistonEngineSimulator();
    EngineSim::Simulator::Parameters params;
    params.SystemType = EngineSim::Simulator::SystemType::NsvOptimized;
    sim->initialize(params);
    sim->setSimulationFrequency(4000.0); // Mobile-friendly smooth frequency
    sim->setAudioSampleRate(static_cast<double>(sampleRate));

    g_sim = sim;
    return 1;
}

EMSCRIPTEN_KEEPALIVE
void set_controls(int ignition, int starter, float throttle) {
    g_ignition = (ignition != 0);
    g_starter = (starter != 0);
    g_throttle = throttle;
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
    return g_sim->readAudioOutput(numSamples, outBuffer);
}

} // extern "C"
