/*******************************************************************
** This code is adapted from Breakout.
******************************************************************/
#include <glad/glad.h>
#include <GLFW/glfw3.h>

#include "universe.h"
#include "render/resource_manager.h"

#include <iostream>

// GLFW function declarations
void framebuffer_size_callback(GLFWwindow *window, int width, int height);

void key_callback(GLFWwindow *window, int key, int scancode, int action, int mode);

int main(int argc, char *argv[]) {

    // The width of the screen
    const unsigned int SCREEN_WIDTH = 1280;
    // The height of the screen
    const unsigned int SCREEN_HEIGHT = 720;

    Universe BoidsUniverse(SCREEN_WIDTH, SCREEN_HEIGHT);
    glfwInit();
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
#ifdef __APPLE__
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GL_TRUE);
#endif
    glfwWindowHint(GLFW_RESIZABLE, false);

    GLFWwindow *window = glfwCreateWindow(SCREEN_WIDTH, SCREEN_HEIGHT, "Boids", nullptr, nullptr);
    glfwMakeContextCurrent(window);
    glfwSetWindowUserPointer(window, &BoidsUniverse);

    // glad: load all OpenGL function pointers
    // ---------------------------------------
    if (!gladLoadGLLoader((GLADloadproc) glfwGetProcAddress)) {
        std::cout << "Failed to initialize GLAD" << std::endl;
        return -1;
    }

    glfwSetKeyCallback(window, key_callback);
    glfwSetFramebufferSizeCallback(window, framebuffer_size_callback);

    // OpenGL configuration
    // --------------------
    // Get frame buffer size; needed for e.g. retina displays, where screen coordinate is not equal to pixels
    // https://www.glfw.org/docs/latest/window.html#window_fbsize
    // int frameBufferWidth, frameBufferHeight;
    // glfwGetFramebufferSize(window, &frameBufferWidth, &frameBufferHeight);
    // glViewport(0, 0, frameBufferWidth, frameBufferHeight);
    // framebuffer_size_callback(window, frameBufferWidth, frameBufferHeight);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

    // initialize game
    // ---------------
    BoidsUniverse.Init();

    // deltaTime variables
    // -------------------
    float deltaTime;
    float lastFrame = (float) glfwGetTime();

    while (!glfwWindowShouldClose(window)) {
        // calculate delta time
        float currentFrame = (float) glfwGetTime();
        deltaTime = currentFrame - lastFrame;
        lastFrame = currentFrame;
        glfwPollEvents();

        // manage user input
        BoidsUniverse.ProcessInput(deltaTime);

        // update game state
        BoidsUniverse.Update(deltaTime);

        // render
        glClearColor(0.0f, 0.0f, 0.1f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);
        BoidsUniverse.Render(deltaTime);

        glfwSwapBuffers(window);
    }

    // delete all resources as loaded using the resource manager
    // ---------------------------------------------------------
    ResourceManager::Clear();

    glfwTerminate();
    return 0;
}

void key_callback(GLFWwindow *window, int key, int scancode, int action, int mode) {
    // when a user presses the escape key, we set the WindowShouldClose property to true, closing the application
    if (key == GLFW_KEY_ESCAPE && action == GLFW_PRESS)
        glfwSetWindowShouldClose(window, true);
    Universe* uni = reinterpret_cast<Universe*>(glfwGetWindowUserPointer(window));
    if (key >= 0 && key < 1024) {
        if (action == GLFW_PRESS)
            uni->keys[key] = true;
        else if (action == GLFW_RELEASE)
            uni->keys[key] = false;
    }
}

void framebuffer_size_callback(GLFWwindow *window, int width, int height) {
    // make sure the viewport matches the new window dimensions; note that width and
    // height will be significantly larger than specified on retina displays.
    glViewport(0, 0, width, height);
}