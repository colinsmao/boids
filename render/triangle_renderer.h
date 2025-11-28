/*******************************************************************
** This code is part of Breakout.
**
** Breakout is free software: you can redistribute it and/or modify
** it under the terms of the CC BY 4.0 license as published by
** Creative Commons, either version 4 of the License, or (at your
** option) any later version.
******************************************************************/
#ifndef TRIANGLE_RENDERER_H
#define TRIANGLE_RENDERER_H

#include "glad/glad.h"
#include "glm/glm.hpp"
#include "glm/gtc/matrix_transform.hpp"

#include "texture.h"
#include "shader.h"

class TriangleRenderer {
  public:
    // Constructor (inits shaders/shapes)
    TriangleRenderer(Shader &shader);
    // Destructor
    ~TriangleRenderer();
    // Renders a defined quad textured with given sprite
    void DrawTriangle(glm::vec2 position,
                      glm::vec2 size = glm::vec2(10.0f, 10.0f),
                      float direction = 0.0f,
                      glm::vec3 color = glm::vec3(1.0f));
    void DrawTriangle(glm::vec2 position,
                      glm::vec2 size = glm::vec2(10.0f, 10.0f),
                      glm::vec2 direction = glm::vec2(1.0f, 0.0f),
                      glm::vec3 color = glm::vec3(1.0f));
  private:
    // Render state
    Shader shader;
    unsigned int triVAO;
    int vertexColorLocation;
    // Initializes and configures the quad's buffer and vertex attributes
    void initRenderData();
};

#endif