cmake_minimum_required(VERSION 3.22)
project(boids)

target_sources(boids PUBLIC
        resource_manager.cpp shader.cpp texture.cpp
        sprite_renderer.cpp triangle_renderer.cpp text_renderer.cpp
        )