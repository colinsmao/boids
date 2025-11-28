#include <cmath>
#include <array>
#include <vector>

#include "universe.h"
#include "boid_object.h"
#include "render/triangle_renderer.h"
#include "vector_arithmetic.h"

// for printing glm stuff
#define GLM_ENABLE_EXPERIMENTAL
#include <iostream>
#include <glm/ext.hpp>

BoidObject::BoidObject(Universe &universe, unsigned int id,
                       float pos_x, float pos_y, float vel_x, float vel_y, float acc_x, float acc_y,
                       glm::vec2 size, glm::vec3 color) :
        universe(universe), settings(universe.settings), id(id),
        pos({pos_x, pos_y}),
        vel(std::shared_ptr<std::array<float, vec::NDIMS>>(new std::array<float, vec::NDIMS>{vel_x, vel_y})),
        acc({acc_x, acc_y}),
        size(size), color(color) {

    grid_pos[0] = std::floor(pos[0] / settings.GRID_SIZE);
    grid_pos[1] = std::floor(pos[1] / settings.GRID_SIZE);

    BoidObject *head_ptr = universe.boids_grid[grid_pos[0]][grid_pos[1]];
    next = head_ptr;
    if (head_ptr) {
        head_ptr->prev = this;
    }
    universe.boids_grid[grid_pos[0]][grid_pos[1]] = this;

//    dist.reserve(settings.NUM_BOIDS);
//    disp.reserve(settings.NUM_BOIDS);
//    acc_rule2_pre.reserve(settings.NUM_BOIDS);
//    for (int i = 0; i < settings.NUM_BOIDS; i++) {
//        dist.push_back(0.0f);
//        disp.push_back({0.0f, 0.0f});
//        acc_rule2_pre.push_back({0.0f, 0.0f});
//    }
}

//template<class T>
//void BoidObject::MaskedMean(std::vector<T> &in_vec, T &init, bool skip_self, float dist_thresh) {
//    // calculate the mean of in_vec, skipping index == id
//    int count = 0;
//    for (auto [i, j] : NEIGHBORS) {
//        if ((grid_pos[0] + i < 0) || (grid_pos[0] + i >= settings.GRID_WIDTH)) { continue; }
//        if ((grid_pos[1] + j < 0) || (grid_pos[1] + j >= settings.GRID_HEIGHT)) { continue; }
//        BoidObject *b = universe.boids_grid[grid_pos[0] + i][grid_pos[1] + j];
//        while (b) {
//            unsigned int bid = b->id;
//            b = b->next;
//            if (skip_self && bid == id) { continue; }
//            if (dist[bid] > dist_thresh) { continue; }
//            for (int d = 0; d < vec::NDIMS; d++) {
//                init[d] += in_vec[bid][d];
//            }
//            count++;
//        }
//    }
////    for (int i = 0; i < in_vec.size(); i++) {
////        if (skip_self && i == id) { continue; }
////        if (dist[i] > dist_thresh) { continue; }
////        for (int j = 0; j < vec::NDIMS; j++) {
////            init[j] += in_vec[i][j];
////        }
////        count++;
////    }
//    if (count > 0) {
//        for (int d = 0; d < vec::NDIMS; d++) {
//            init[d] /= (float) count;
//        }
//    }
//}

void BoidObject::CalculateRule1(float dt) {

    // rule 1 - boids fly towards (perceived) center of mass of nearby boids
    vec::clear(acc_rule1, 0.0f);
    int count = 0;
    for (auto [i, j] : NEIGHBORS) {
        if ((grid_pos[0] + i < 0) || (grid_pos[0] + i >= settings.GRID_WIDTH)) { continue; }
        if ((grid_pos[1] + j < 0) || (grid_pos[1] + j >= settings.GRID_HEIGHT)) { continue; }
        BoidObject *b = universe.boids_grid[grid_pos[0] + i][grid_pos[1] + j];
        while (b) {
            unsigned int bid = b->id;
            b = b->next;
            if (bid == id) { continue; }
            if (dist[bid] > settings.RULE_1_RADIUS) { continue; }
            vec::add(acc_rule1, disp[bid]);
            count++;
        }
    }
    if (count > 0) { vec::scale(acc_rule1, 1 / (float) count); }
    vec::scale(acc_rule1, settings.RULE_1_WEIGHT);

}
void BoidObject::CalculateRule2(float dt) {

    // rule 2 - boids avoid other boids: inverse power law with exponent -alpha for each target
    vec::clear(acc_rule2, 0.0f);
    int count = 0;
    for (auto [i, j] : NEIGHBORS) {
        if ((grid_pos[0] + i < 0) || (grid_pos[0] + i >= settings.GRID_WIDTH)) { continue; }
        if ((grid_pos[1] + j < 0) || (grid_pos[1] + j >= settings.GRID_HEIGHT)) { continue; }
        BoidObject *b = universe.boids_grid[grid_pos[0] + i][grid_pos[1] + j];
        while (b) {
            unsigned int bid = b->id;
            b = b->next;
            if (bid == id) { continue; }
            if (dist[bid] > 0.0f) {
                vec::add_scale(acc_rule2, disp[bid], -std::powf(dist[bid], -3));
            }
            count++;
        }
    }
    if (count > 0) { vec::scale(acc_rule2, 1 / (float) count); }
    vec::scale(acc_rule2, settings.RULE_2_WEIGHT);
    vec::clamp(acc_rule2, -settings.ACC_CLAMP / 2, settings.ACC_CLAMP / 2);

}
void BoidObject::CalculateRule3(float dt) {

    // rule 3 - boids try to match (perceived) velocity of nearby boids
    vec::clear(acc_rule3, 0.0f);
    int count = 0;
    for (auto [i, j] : NEIGHBORS) {
        if ((grid_pos[0] + i < 0) || (grid_pos[0] + i >= settings.GRID_WIDTH)) { continue; }
        if ((grid_pos[1] + j < 0) || (grid_pos[1] + j >= settings.GRID_HEIGHT)) { continue; }
        BoidObject *b = universe.boids_grid[grid_pos[0] + i][grid_pos[1] + j];
        while (b) {
            unsigned int bid = b->id;
            b = b->next;
            if (dist[bid] > settings.RULE_3_RADIUS) { continue; }
            vec::add(acc_rule3, *universe.vels[bid]);
            count++;
        }
    }
    if (count > 0) { vec::scale(acc_rule3, 1 / (float) count); }
    vec::subtract(acc_rule3, *vel);
    vec::scale(acc_rule3, settings.RULE_3_WEIGHT);

}
void BoidObject::CalculateRuleS(float dt) {

    // target speed
    if (std::abs(spd) < 0.00001) {  // prevents exploding acceleration
        float theta = universe.rand01() * 2 * M_PI;
        acc_speed = {std::sinf(theta), std::cosf(theta)};
        vec::scale(acc_speed, settings.RULE_SPEED_TARGET);
    } else {
        vec::set_scale(acc_speed, *vel, (settings.RULE_SPEED_TARGET/spd - 1));
    }
    vec::scale(acc_speed, settings.RULE_SPEED_WEIGHT);

}
void BoidObject::CalculateRuleW(float dt) {

    // wall repulsion
    acc_walls[0] = std::powf(pos[0], -2);
    acc_walls[0] -= std::powf(universe.settings.WIDTH - pos[0], -2);
    acc_walls[1] = std::powf(pos[1], -2);
    acc_walls[1] -= std::powf(universe.settings.HEIGHT - pos[1], -2);
    vec::scale(acc_walls, settings.RULE_WALL_WEIGHT);

}

void BoidObject::CalculateAcceleration(float dt) {

    CalculateRule1(dt);
    CalculateRule2(dt);
    CalculateRule3(dt);
    CalculateRuleS(dt);
    CalculateRuleW(dt);

    // circular motion
    if (settings.RULE_CIRCULAR_RADIUS > 0.0f) {
        acc_circl[0] = -dir[1];
        acc_circl[1] = dir[0];
        vec::scale(acc_circl, spd * spd / settings.RULE_CIRCULAR_RADIUS);
    } else {
        vec::clear(acc_circl);
    }

    if (false) {
        std::cout << dt * 1000 << " "
                  << glm::length(glm::vec2((*vel)[0], (*vel)[1])) << " "
                  << glm::length(glm::vec2((acc)[0], (acc)[1])) << " "
                  << "- "
                  << glm::length(glm::vec2(acc_rule1[0], acc_rule1[1])) << " "
                  << glm::length(glm::vec2(acc_rule2[0], acc_rule2[1])) << " "
                  << glm::length(glm::vec2(acc_rule3[0], acc_rule3[1])) << " "
                  << glm::length(glm::vec2(acc_speed[0], acc_speed[1])) << " "
                  << glm::length(glm::vec2(acc_walls[0], acc_walls[1])) << std::endl;
    }

    // add together all the above accelerations
    vec::clear(acc, 0.0f);
    vec::add(acc, acc_rule1);
    vec::add(acc, acc_rule2);
    vec::add(acc, acc_rule3);
    vec::add(acc, acc_speed);
    vec::add(acc, acc_walls);
    vec::add(acc, acc_circl);
    vec::clamp(acc, -settings.ACC_CLAMP, settings.ACC_CLAMP);

}

void BoidObject::ApplyAcceleration(float dt) {
    // apply acceleration to velocity, with simple Euler method
    vec::add_scale(*vel, acc, dt * settings.TIME_SCALE);
    vec::clamp(*vel, -1000.0f, 1000.0f);

    // additional variables (speed, direction)
    spd = vec::length(*vel);
    vec::set_scale(dir, *vel, 1 / spd);
}

void BoidObject::ApplyVelocity(float dt) {
    // apply velocity to position, with simple Euler method
    vec::add_scale(pos, *vel, dt * settings.TIME_SCALE);

    // check if outside window bounds and if so, restore at correct position and reverse velocity
    bool rev_x = false, rev_y = false;
    if (pos[0] <= 0.0f) {
        rev_x = true;
        pos[0] = 0.0f;
    } else if (pos[0] >= (float) settings.WIDTH) {
        rev_x = true;
        pos[0] = std::nextafterf(settings.WIDTH, 0.0f);
    }
    if (rev_x) {
        (*vel)[0] = -(*vel)[0];
    }
    if (pos[1] <= 0.0f) {
        rev_y = true;
        pos[1] = 0.0f;
    } else if (pos[1] >= (float) settings.HEIGHT) {
        rev_y = true;
        pos[1] = std::nextafterf(settings.HEIGHT, 0.0f);
    }
    if (rev_y) {
        (*vel)[1] = -(*vel)[1];
    }
}

void BoidObject::Draw(TriangleRenderer &renderer) {
    renderer.DrawTriangle(glm::vec2(pos[0], pos[1]),
                          size,
                          glm::normalize(glm::vec2 ((*vel)[0], (*vel)[1])),
                          color);
}
