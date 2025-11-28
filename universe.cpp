#include <cmath>
#include <iomanip>
#include <sstream>

#include "universe.h"
#include "vector_arithmetic.h"
#include "boid_object.h"
#include "render/resource_manager.h"
#include "render/sprite_renderer.h"
#include "render/triangle_renderer.h"
#include "render/text_renderer.h"

// for printing glm stuff
#define GLM_ENABLE_EXPERIMENTAL
#include <iostream>
#include <glm/ext.hpp>

// Game-related State data
SpriteRenderer *sprite_renderer;
TriangleRenderer *triangle_renderer;
TextRenderer *text_renderer;

Universe::Universe(unsigned int width, unsigned int height)
        : state(GAME_ACTIVE), keys(), distribution(0.0f, 1.0f) {
    settings.WIDTH = width;
    settings.HEIGHT = height;
    // number of grid partitions: ceiling of window size / grid size
    settings.GRID_WIDTH = settings.WIDTH / settings.GRID_SIZE
            + (settings.WIDTH % settings.GRID_SIZE != 0);
    settings.GRID_HEIGHT = settings.HEIGHT / settings.GRID_SIZE
            + (settings.HEIGHT % settings.GRID_SIZE != 0);
}

float Universe::rand01() { return distribution(generator); };  // random float between 0 and 1
float Universe::rand11() { return 2.0f * distribution(generator) - 1.0f; };  // float between -1 and 1

void Universe::Init() {

    // load shaders
    ResourceManager::LoadShader("shaders/triangle.vert", "shaders/triangle.frag", nullptr, "triangle");
    ResourceManager::LoadShader("shaders/sprite.vert", "shaders/sprite.frag", nullptr, "sprite");
    // configure shaders
    ResourceManager::GetShader("triangle").Use().SetInteger("triangle", 0);
    ResourceManager::GetShader("triangle").SetVector2f("scale", glm::vec2(2.0f / settings.WIDTH, 2.0f / settings.HEIGHT));
    ResourceManager::GetShader("sprite").Use().SetInteger("image", 0);
    ResourceManager::GetShader("sprite").SetMatrix4("projection",
                                                    glm::ortho(0.0f,
                                                               static_cast<float>(settings.WIDTH),
                                                               static_cast<float>(settings.HEIGHT),
                                                               0.0f,
                                                               -1.0f,
                                                               1.0f));
    // load textures
    ResourceManager::LoadTexture("textures/background.jpg", false, "background");
    // set render-specific controls
    sprite_renderer = new SpriteRenderer(ResourceManager::GetShader("sprite"));
    triangle_renderer = new TriangleRenderer(ResourceManager::GetShader("triangle"));
    text_renderer = new TextRenderer(settings.WIDTH, settings.HEIGHT);
    text_renderer->Load("fonts/Menlo-Bold.ttf", 16);

    // create boids
    glm::vec2 size = glm::vec2(3 * settings.BOID_RADIUS, settings.BOID_RADIUS);
    // boids.reserve(settings.NUM_BOIDS);
    // vels.reserve(settings.NUM_BOIDS);

    // init boids grid partition
    boids_grid = *(new std::vector<std::vector<BoidObject*>>(settings.GRID_WIDTH,
            std::vector<BoidObject*>(settings.GRID_HEIGHT, nullptr)));

    for (int i = 0; i < settings.NUM_BOIDS; i++) {
        BoidObject *boid = new BoidObject(*this, i,
                        rand11() * settings.INIT_POS_RANGE + settings.WIDTH / 2,
                        rand11() * settings.INIT_POS_RANGE + settings.HEIGHT / 2,
                        rand01() * settings.INIT_VEL_RANGE,
                        rand11() * settings.INIT_VEL_RANGE,
                        0.0f,
                        0.0f,
                        size * ((i == 0) ? 2 : 1),
                        glm::vec3(1.0f, 0.0f, 0.0f));
        boids[i] = boid;
        vels[i] = std::shared_ptr<std::array<float, vec::NDIMS>>(boid->vel);  // make a shared pointer to boid.vel
    }
}

void Universe::CalculateDisplacements() {
    // calculate (symmetric) displacements, within grid-cells
    for (int i = 0; i < settings.GRID_WIDTH; i++) {
        for (int j = 0; j < settings.GRID_HEIGHT; j++) {
            for (auto [i0, j0] : NEIGHBORS_HALF) {
                if ((i + i0 < 0) || (i + i0 >= settings.GRID_WIDTH)) { continue; }
                if ((j + j0 < 0) || (j + j0 >= settings.GRID_HEIGHT)) { continue; }

                BoidObject *b1 = boids_grid[i][j];
                while (b1) {
                    BoidObject *b2 = boids_grid[i + i0][j + j0];
                    while (b2) {
                        if (b1 == b2) {
                            b2 = b2->next;
                            continue;
                        }
                        float dist = 0;
                        for (int d = 0; d < vec::NDIMS; d++) {
                            float disp = b2->pos[d] - b1->pos[d];
                            b1->disp[b2->id][d] = disp;
                            b2->disp[b1->id][d] = -disp;
                            dist += disp * disp;  // std::pow(disp, 2);
                        }
                        dist = std::sqrt(dist);
                        b1->dist[b2->id] = dist;
                        b2->dist[b1->id] = dist;

                        b2 = b2->next;
                    }
                    b1 = b1->next;
                }
            }
        }
    }

    // fill symmetric values (save half the calls, and can also do distance filtering)
//    for (int i = 0; i < boids.size(); i++) {
//        BoidObject *b1 = boids[i];
//        for (int j = 0; j < i; j++) {
//            BoidObject *b2 = boids[j];
//            float dist = 0;
//            for (int d = 0; d < vec::NDIMS; d++) {
//                float disp = b2->pos[d] - b1->pos[d];
//                b1->disp[j][d] = disp;
//                b2->disp[i][d] = -disp;
//                dist += std::pow(disp, 2);
//            }
//            dist = std::sqrt(dist);
//            b1->dist[j] = dist;
//            b2->dist[i] = dist;
//        }
//    }
}

void Universe::Update(float dt) {
    // update boids
    ddt += dt;
    if (100 * ddt > settings.UPDATE_STEP) {
        for (int i = 0; i < settings.NUM_BOIDS; i++) {
            ChangeGrid(boids[i]);
        }
        CalculateDisplacements();

        // #pragma omp parallel for num_threads(8) default(none)
        for (int i = 0; i < settings.NUM_BOIDS; i++) {
            boids[i]->CalculateAcceleration(ddt);
        }

        for (int i = 0; i < settings.NUM_BOIDS; i++) {
            boids[i]->ApplyAcceleration(ddt);
        }
        ddt = 0;
    }
    for (int i = 0; i < settings.NUM_BOIDS; i++) {
        boids[i]->ApplyVelocity(dt);
    }
    /* print #boids in each grid cell, for debug
    int nn = 0;
    for (int i = 0; i < boids_grid.size(); i++) {
        for (int j = 0; j < boids_grid[i].size(); j++) {
            BoidObject* p = boids_grid[i][j];
            int n = 0;
            while (p) {
                if ((n > 0) && !p->prev) { throw std::exception(); }
                n++;
                nn++;
                p = p->next;
            }
            std::cout << n << " ";
        }
        std::cout << std::endl;
    }
    std::cout << nn << " -------" << std::endl;
    */
    if (false) {  // print mean stats
        float mvel = 0, macc = 0, macc1 = 0, macc2 = 0, macc3 = 0, maccs = 0, maccw = 0;
        for (int i = 0; i < settings.NUM_BOIDS; i++) {
            BoidObject* boid = boids[i];
            boid->ApplyAcceleration(dt);
            mvel += vec::length(*boid->vel);
            macc += vec::length(boid->acc);
            macc1 += vec::length(boid->acc_rule1);
            macc2 += vec::length(boid->acc_rule2);
            macc3 += vec::length(boid->acc_rule3);
            maccs += vec::length(boid->acc_speed);
            maccw += vec::length(boid->acc_walls);
        }

        float n = (float) settings.NUM_BOIDS;
        std::cout << dt * 1000 << " " << mvel / n << " " << macc / n << " - "
                  << macc1 / n << " " << macc2 / n << " " << macc3 / n << " "
                  << maccs / n << " " << maccw / n << " "
                  << std::endl;
    }
}

void Universe::ProcessInput(float dt) {

}

void Universe::Render(float dt) {
    if (state == GAME_ACTIVE) {
        // draw background
        // sprite_renderer->DrawSprite(ResourceManager::GetTexture("background"), glm::vec2(0.0f, 0.0f),
        //                             glm::vec2(width, height), 0.0f);
        // draw boids
        for (int i = 0; i < settings.NUM_BOIDS; i++) {
            boids[i]->Draw(*triangle_renderer);
        }
        std::stringstream ss; ss << std::fixed << std::setprecision(2) << dt * 1000;
        text_renderer->RenderText(ss.str() + "ms", 12.0f, 12.0f, 1.0f, glm::vec3(0.6));
    }
}

bool Universe::ChangeGrid(BoidObject* boid_ptr) {
    int new_grid_pos_x = std::floor(boid_ptr->pos[0] / settings.GRID_SIZE);
    int new_grid_pos_y = std::floor(boid_ptr->pos[1] / settings.GRID_SIZE);

    if ((new_grid_pos_x == boid_ptr->grid_pos[0]) && (new_grid_pos_y == boid_ptr->grid_pos[1])) {  // no change
        return false;
    }
    //std::cout << "move " << boid_ptr->grid_pos[0] << "->" << new_grid_pos_x << " | "
    //          << boid_ptr->grid_pos[1] << "->" << new_grid_pos_y << std::endl;

    // delete this from its position in boids_grid
    if (boid_ptr->next) {
        (boid_ptr->next)->prev = boid_ptr->prev;
    }
    if (boid_ptr->prev) {
        (boid_ptr->prev)->next = boid_ptr->next;
    } else {  // no prev pointer, so is initial pointer
        if (boids_grid[boid_ptr->grid_pos[0]][boid_ptr->grid_pos[1]] != boid_ptr) { throw std::exception(); }
        boids_grid[boid_ptr->grid_pos[0]][boid_ptr->grid_pos[1]] = boid_ptr->next;
    }

    // add this as the head of the new grid partition
    BoidObject *head_ptr = boids_grid[new_grid_pos_x][new_grid_pos_y];
    boid_ptr->prev = nullptr;
    boid_ptr->next = head_ptr;
    if (head_ptr) {
        if (head_ptr->prev) { throw std::exception(); }
        head_ptr->prev = boid_ptr;
    }
    boid_ptr->grid_pos[0] = new_grid_pos_x;
    boid_ptr->grid_pos[1] = new_grid_pos_y;
    boids_grid[new_grid_pos_x][new_grid_pos_y] = boid_ptr;

    return true;
}
