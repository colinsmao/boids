#ifndef BOIDOBJECT_H
#define BOIDOBJECT_H

#include <array>

#include <glad/glad.h>
#include <glm/glm.hpp>

#include "vector_arithmetic.h"
#include "render/triangle_renderer.h"

// forward declare - boid_object.h is included in universe.h, which defines these classes
class Universe;
class Settings;

inline const unsigned int MAX_BOIDS = 1024;

// BoidObject description
class BoidObject {
  public:
    unsigned int id;
    Universe &universe;
    Settings &settings;
    // grid partition vars
    int grid_pos[2];
    BoidObject *next = nullptr;
    BoidObject *prev = nullptr;
    // boid state
    std::array<float, vec::NDIMS> pos, acc;                     // position and acceleration
    std::shared_ptr<std::array<float, vec::NDIMS>> vel;         // velocity as a shared pointer
    float spd;                                                  // speed
    std::array<float, vec::NDIMS> dir;                          // direction (normalized velocity)
    std::array<std::array<float, vec::NDIMS>, MAX_BOIDS> disp;  // displacement from other boids
    std::array<float, MAX_BOIDS> dist;                          // distance from other boids
    // boid appearance
    glm::vec2 size;
    glm::vec3 color;
    // constructor(s)
    BoidObject(Universe &universe, unsigned int id,
               float pos_x = 0, float pos_y = 0,
               float vel_x = 0, float vel_y = 0,
               float acc_x = 0, float acc_y = 0,
               glm::vec2 size = glm::vec2(1.0f),
               glm::vec3 color = glm::vec3(1.0f));
    // boid movement
    void CalculateAcceleration(float dt);
    void CalculateRule1(float dt);
    void CalculateRule2(float dt);
    void CalculateRule3(float dt);
    void CalculateRuleS(float dt);
    void CalculateRuleW(float dt);
    void ApplyAcceleration(float dt);
    void ApplyVelocity(float dt);
    // draw
    void Draw(TriangleRenderer &renderer);
  public:
    // internal variables
    std::array<float, vec::NDIMS> acc_rule1 = {0.0f, 0.0f};
    std::array<std::array<float, vec::NDIMS>, MAX_BOIDS> acc_rule2_pre;  // pre-allocated space for rule2 calculations
    std::array<float, vec::NDIMS> acc_rule2 = {0.0f, 0.0f};
    std::array<float, vec::NDIMS> acc_rule3 = {0.0f, 0.0f};
    std::array<float, vec::NDIMS> acc_speed = {0.0f, 0.0f};
    std::array<float, vec::NDIMS> acc_walls = {0.0f, 0.0f};
    std::array<float, vec::NDIMS> acc_circl = {0.0f, 0.0f};
};

#endif