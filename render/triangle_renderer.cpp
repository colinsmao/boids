/*******************************************************************
** This code is part of Breakout.
**
** Breakout is free software: you can redistribute it and/or modify
** it under the terms of the CC BY 4.0 license as published by
** Creative Commons, either version 4 of the License, or (at your
** option) any later version.
******************************************************************/
#include "triangle_renderer.h"

TriangleRenderer::TriangleRenderer(Shader &shader) {
    this->shader = shader;
    this->initRenderData();
}

TriangleRenderer::~TriangleRenderer() {
    glDeleteVertexArrays(1, &this->triVAO);
}

void TriangleRenderer::initRenderData() {
    // configure VAO/VBO
    unsigned int VBO;
//  float vertices[] = {
//      // pos      // tex
//      0.0f, 1.0f, 0.0f, 1.0f,
//      1.0f, 0.0f, 1.0f, 0.0f,
//      0.0f, 0.0f, 0.0f, 0.0f,
//
//      0.0f, 1.0f, 0.0f, 1.0f,
//      1.0f, 1.0f, 1.0f, 1.0f,
//      1.0f, 0.0f, 1.0f, 0.0f
//  };
    float vertices[] = {
            -0.5f, 0.5f,  // bottom right
            -0.5f, -0.5f,  // bottom left
            0.5f, 0.0f   // top
    };

    glGenBuffers(1, &VBO);
    glBindBuffer(GL_ARRAY_BUFFER, VBO);
    // the vert buffer is static, and will be transformed by the vertex shader before drawing
    glBufferData(GL_ARRAY_BUFFER, sizeof(vertices), vertices, GL_STATIC_DRAW);

    glGenVertexArrays(1, &this->triVAO);
    glBindVertexArray(this->triVAO);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 2 * sizeof(float), (void *) 0);
    // glBindBuffer(GL_ARRAY_BUFFER, 0);
    // glBindVertexArray(0);

    this->vertexColorLocation = glGetUniformLocation(shader.ID, "triColor");
}

void TriangleRenderer::DrawTriangle(glm::vec2 position, glm::vec2 size, float direction, glm::vec3 color) {
    DrawTriangle(position, size, glm::vec2(glm::cos(direction), glm::sin(direction)), color);
}

void TriangleRenderer::DrawTriangle(glm::vec2 position, glm::vec2 size, glm::vec2 direction, glm::vec3 color) {
    // prepare transformations
    this->shader.Use();

    this->shader.SetVector2f("size", size);
    this->shader.SetVector2f("pos", position);
    // this->shader.SetMatrix2("rot", glm::mat2(1.0f));
    this->shader.SetVector2f("dir", direction);

    glBindVertexArray(this->triVAO);

    glUniform4f(this->vertexColorLocation, color.r, color.g, color.b, 1.0f);
    // glUniform4f(this->vertexColorLocation, position[0] / 800, position[1] / 600, 1.0f, 1.0f);

    glDrawArrays(GL_TRIANGLES, 0, 3);
    // glDrawArraysInstanced(GL_TRIANGLES, 0, 3, 1024);
    glBindVertexArray(0);
}