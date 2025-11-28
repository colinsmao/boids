#ifndef UNIVERSE_H
#define UNIVERSE_H

#include <array>
#include <vector>
#include <random>
#include <unordered_map>

#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <glm/glm.hpp>

#include "boid_object.h"

// Represents the current state of the game
enum UniverseState {
    GAME_ACTIVE,
    GAME_MENU,
    GAME_WIN
};

struct Settings {
    unsigned int NUM_BOIDS = 512;           // number of boids - int vs floats below
    unsigned int WIDTH = 1280;              // width of the window, in pixels
    unsigned int HEIGHT = 720;              // height of the window, in pixels
    float TIME_SCALE = 1.0f;                // time scale, i.e. scale time step dt
    float UPDATE_STEP = 0.067f;             // update timestep for acceleration in seconds (expensive)
    float BOID_RADIUS = 1.0f;               // size of a boid
    float INIT_POS_RANGE = 200.0f;          // initial position range, about (0, 0)
    float INIT_VEL_RANGE = 100.0f;          // initial velocity range, about (0, 0)
    float ACC_CLAMP = 1000.0f;              // clamp maximum magnitude of acceleration
    float RULE_1_WEIGHT = 8.0f;             // weight for rule 1 - COM
    float RULE_1_RADIUS = 50.0f;            // radius for rule 1
    float RULE_2_WEIGHT = 400000.0f;        // weight for rule 2 - 1/r^2 repulsion
    float RULE_3_WEIGHT = 1.8f;             // weight for rule 3 - match velocity
    float RULE_3_RADIUS = 20.0f;            // radius for rule 3
    float RULE_SPEED_TARGET = 160.0f;       // target speed
    float RULE_SPEED_WEIGHT = 0.8f;         // weight for target speed rule
    float RULE_WALL_WEIGHT = 1200000.0f;    // weight for wall 1/r^2 repulsion
    float RULE_CIRCULAR_RADIUS = 0.0f;      // circular radius - positive for counterclockwise

    int GRID_SIZE = 50;                     // size of a grid partitioning cell
    int GRID_WIDTH = WIDTH / GRID_SIZE;
    int GRID_HEIGHT = HEIGHT / GRID_SIZE;

    Settings() {
        if (NUM_BOIDS > MAX_BOIDS) throw std::exception();
    }
};

const std::vector<std::pair<int, int>> NEIGHBORS = {{-1, -1}, {-1, 0}, {-1, 1},
                                                    {0, -1}, {0, 0}, {0, 1},
                                                    {1, -1},{1, 0}, {1, 1}};
const std::vector<std::pair<int, int>> NEIGHBORS_HALF = {{0, 0}, {0, 1},
                                                         {1, -1}, {1, 0}, {1, 1}};

class Universe {
  public:
    // game state
    Settings settings;
    UniverseState state;
    bool keys[1024];
    std::array<BoidObject*, MAX_BOIDS> boids;
    std::array<std::shared_ptr<std::array<float, vec::NDIMS>>, MAX_BOIDS> vels;
    float ddt = 0;  // float that accumulates dt
    // grid partitioning
    std::vector<std::vector<BoidObject*>> boids_grid;

    // random number generator
    std::default_random_engine generator;
    std::uniform_real_distribution<float> distribution;
    float rand01();
    float rand11();

    // constructor
    Universe(unsigned int width, unsigned int height);

    // initialize universe state (load all shaders/textures, spawn boids)
    void Init();

    // loops
    void ProcessInput(float dt);

    bool ChangeGrid(BoidObject* boid_ptr);
    void CalculateDisplacements();
    void Update(float dt);

    void Render(float dt);
};

#endif