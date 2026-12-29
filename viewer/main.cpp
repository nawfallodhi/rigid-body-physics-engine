// Minimal OpenGL viewer: fixed-timestep loop, orbit camera, spheres over a floor.
// Uses legacy (fixed-function) OpenGL so there is no loader to set up.
#include <GLFW/glfw3.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>
#include <random>

#include "engine/world.hpp"

namespace {

constexpr double kPi = 3.14159265358979323846;

// ---------- orbit camera ----------
struct Camera {
    double yaw = 35.0, pitch = 25.0, dist = 22.0;
    double tx = 0.0, ty = 3.0, tz = 0.0;
} cam;

void onScroll(GLFWwindow*, double, double dy) {
    cam.dist = std::clamp(cam.dist * std::pow(0.9, dy), 3.0, 120.0);
}

// ---------- unit sphere mesh ----------
struct Mesh {
    std::vector<float> verts;  // positions == normals for a unit sphere
    std::vector<unsigned> idx;
};

Mesh buildSphere(int stacks, int slices) {
    Mesh m;
    for (int i = 0; i <= stacks; ++i) {
        const double phi = kPi * i / stacks;
        for (int j = 0; j <= slices; ++j) {
            const double theta = 2.0 * kPi * j / slices;
            m.verts.push_back(float(std::sin(phi) * std::cos(theta)));
            m.verts.push_back(float(std::cos(phi)));
            m.verts.push_back(float(std::sin(phi) * std::sin(theta)));
        }
    }
    for (int i = 0; i < stacks; ++i) {
        for (int j = 0; j < slices; ++j) {
            const unsigned a = i * (slices + 1) + j;
            const unsigned b = a + slices + 1;
            m.idx.insert(m.idx.end(), {a, b, a + 1, a + 1, b, b + 1});
        }
    }
    return m;
}

void hsvToRgb(double h, float& r, float& g, float& b) {
    const double s = 0.65, v = 0.95;
    const int i = int(h * 6.0);
    const double f = h * 6.0 - i, p = v * (1 - s), q = v * (1 - f * s), t = v * (1 - (1 - f) * s);
    double R = v, G = t, B = p;
    switch (i % 6) {
        case 1: R = q; G = v; B = p; break;
        case 2: R = p; G = v; B = t; break;
        case 3: R = p; G = q; B = v; break;
        case 4: R = t; G = p; B = v; break;
        case 5: R = v; G = p; B = q; break;
        default: break;
    }
    r = float(R); g = float(G); b = float(B);
}

// ---------- scene ----------
void resetScene(phys::World& w) {
    w.bodies.clear();
    std::mt19937 rng(1);
    std::uniform_real_distribution<double> jitter(-0.25, 0.25);
    std::uniform_real_distribution<double> radius(0.35, 0.6);
    for (int layer = 0; layer < 4; ++layer) {
        for (int ix = -2; ix <= 2; ++ix) {
            for (int iz = -2; iz <= 2; ++iz) {
                const double r = radius(rng);
                const double mass = 4.0 * r * r * r;  // heavier when bigger
                w.addSphere({ix * 1.3 + jitter(rng), 3.0 + layer * 1.4, iz * 1.3 + jitter(rng)}, r, mass, 0.5);
            }
        }
    }
}

void drawFloor(double y) {
    const float half = 30.0f;
    glDisable(GL_LIGHTING);
    glColor3f(0.16f, 0.17f, 0.20f);
    glBegin(GL_QUADS);
    glVertex3f(-half, float(y), -half);
    glVertex3f(-half, float(y), half);
    glVertex3f(half, float(y), half);
    glVertex3f(half, float(y), -half);
    glEnd();
    glColor3f(0.28f, 0.30f, 0.34f);
    glBegin(GL_LINES);
    for (int i = -30; i <= 30; i += 2) {
        glVertex3f(float(i), float(y) + 0.001f, -half);
        glVertex3f(float(i), float(y) + 0.001f, half);
        glVertex3f(-half, float(y) + 0.001f, float(i));
        glVertex3f(half, float(y) + 0.001f, float(i));
    }
    glEnd();
    glEnable(GL_LIGHTING);
}

}  // namespace

int main() {
    if (!glfwInit()) {
        std::fprintf(stderr, "failed to init GLFW\n");
        return 1;
    }
    GLFWwindow* window = glfwCreateWindow(1280, 720, "Rigid-Body Physics Engine", nullptr, nullptr);
    if (!window) {
        std::fprintf(stderr, "failed to create window\n");
        glfwTerminate();
        return 1;
    }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);
    glfwSetScrollCallback(window, onScroll);

    const Mesh sphere = buildSphere(24, 32);

    glEnable(GL_DEPTH_TEST);
    glEnable(GL_LIGHTING);
    glEnable(GL_LIGHT0);
    glEnable(GL_COLOR_MATERIAL);
    glEnable(GL_NORMALIZE);
    glClearColor(0.06f, 0.07f, 0.09f, 1.0f);
    glEnableClientState(GL_VERTEX_ARRAY);
    glEnableClientState(GL_NORMAL_ARRAY);
    glVertexPointer(3, GL_FLOAT, 0, sphere.verts.data());
    glNormalPointer(GL_FLOAT, 0, sphere.verts.data());

    phys::World world;
    world.linearDamping = 0.4;
    resetScene(world);

    const double dt = 1.0 / 120.0;  // fixed physics step
    double accumulator = 0.0;
    double last = glfwGetTime();
    double fpsTimer = 0.0;
    int frames = 0;
    double lastX = 0.0, lastY = 0.0;
    bool dragging = false, rWasDown = false;

    while (!glfwWindowShouldClose(window)) {
        glfwPollEvents();
        if (glfwGetKey(window, GLFW_KEY_ESCAPE) == GLFW_PRESS) glfwSetWindowShouldClose(window, GLFW_TRUE);

        const bool rDown = glfwGetKey(window, GLFW_KEY_R) == GLFW_PRESS;
        if (rDown && !rWasDown) resetScene(world);
        rWasDown = rDown;

        // Orbit with left mouse drag.
        double mx, my;
        glfwGetCursorPos(window, &mx, &my);
        if (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS) {
            if (dragging) {
                cam.yaw += (mx - lastX) * 0.3;
                cam.pitch = std::clamp(cam.pitch + (my - lastY) * 0.3, -89.0, 89.0);
            }
            dragging = true;
        } else {
            dragging = false;
        }
        lastX = mx;
        lastY = my;

        // Fixed-timestep accumulator: physics never depends on frame rate.
        const double now = glfwGetTime();
        const double frame = std::min(now - last, 0.25);
        last = now;
        accumulator += frame;
        while (accumulator >= dt) {
            world.step(dt);
            accumulator -= dt;
        }

        // FPS in the title bar.
        fpsTimer += frame;
        ++frames;
        if (fpsTimer >= 1.0) {
            char title[128];
            std::snprintf(title, sizeof title, "Rigid-Body Physics Engine | %d bodies | %d FPS",
                          int(world.bodies.size()), frames);
            glfwSetWindowTitle(window, title);
            fpsTimer = 0.0;
            frames = 0;
        }

        // ---------- render ----------
        int w, h;
        glfwGetFramebufferSize(window, &w, &h);
        if (h == 0) h = 1;
        glViewport(0, 0, w, h);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        glMatrixMode(GL_PROJECTION);
        glLoadIdentity();
        const double nearP = 0.1, farP = 300.0;
        const double top = nearP * std::tan(60.0 * kPi / 180.0 / 2.0);
        const double right = top * double(w) / double(h);
        glFrustum(-right, right, -top, top, nearP, farP);

        glMatrixMode(GL_MODELVIEW);
        glLoadIdentity();
        glTranslatef(0.0f, 0.0f, float(-cam.dist));
        glRotatef(float(cam.pitch), 1.0f, 0.0f, 0.0f);
        glRotatef(float(cam.yaw), 0.0f, 1.0f, 0.0f);
        glTranslatef(float(-cam.tx), float(-cam.ty), float(-cam.tz));

        const GLfloat lightPos[4] = {0.4f, 1.0f, 0.3f, 0.0f};  // directional, world space
        glLightfv(GL_LIGHT0, GL_POSITION, lightPos);

        drawFloor(world.floorY);

        const double n = double(world.bodies.size());
        for (std::size_t i = 0; i < world.bodies.size(); ++i) {
            const phys::Body& b = world.bodies[i];
            float r, g, bl;
            hsvToRgb(std::fmod(double(i) / std::max(n, 1.0), 1.0), r, g, bl);
            glColor3f(r, g, bl);
            glPushMatrix();
            glTranslatef(float(b.position.x), float(b.position.y), float(b.position.z));
            glScalef(float(b.radius), float(b.radius), float(b.radius));
            glDrawElements(GL_TRIANGLES, GLsizei(sphere.idx.size()), GL_UNSIGNED_INT, sphere.idx.data());
            glPopMatrix();
        }

        glfwSwapBuffers(window);
    }

    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
}
