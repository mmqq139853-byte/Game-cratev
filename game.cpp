#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

const int W = 640, H = 360;

struct Vec3 { float x, y, z; };
inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x+b.x, a.y+b.y, a.z+b.z}; }
inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x-b.x, a.y-b.y, a.z-b.z}; }
inline Vec3 operator*(Vec3 a, float k) { return {a.x*k, a.y*k, a.z*k}; }
inline float dot(Vec3 a, Vec3 b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
inline Vec3 cross(Vec3 a, Vec3 b) { return {a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x}; }

struct Body { Vec3 pos, vel; float radius; uint32_t color; };

struct Engine {
    std::vector<uint32_t> color = std::vector<uint32_t>(W*H);
    std::vector<float> depth = std::vector<float>(W*H);
    std::vector<Body> bodies;
    Vec3 camera{0, 2, -8};

    void clear(uint32_t c) {
        std::fill(color.begin(), color.end(), c);
        std::fill(depth.begin(), depth.end(), 0.0f);
    }
    // ---------- 2D ----------
    void put(int x, int y, uint32_t c) {
        if (x >= 0 && y >= 0 && x < W && y < H) color[y*W + x] = c;
    }
    void rect(int x, int y, int w, int h, uint32_t c) {
        for (int j = y; j < y+h; ++j)
            for (int i = x; i < x+w; ++i) put(i, j, c);
    }
    void circle(int cx, int cy, int r, uint32_t c) {
        for (int y = -r; y <= r; ++y)
            for (int x = -r; x <= r; ++x)
                if (x*x + y*y <= r*r) put(cx+x, cy+y, c);
    }
    // ---------- 3D ----------
    void triangle(Vec3 a, Vec3 b, Vec3 c, uint32_t col) {
        Vec3 n = cross(b-a, c-a), light{-0.4f, 0.8f, -0.5f};
        float len = std::sqrt(dot(n, n));
        if (len == 0) return;
        float k = 0.25f + 0.75f*std::max(0.0f, dot(n, light)/len/std::sqrt(dot(light, light)));
        col = (uint32_t(((col>>16)&255)*k) << 16) | (uint32_t(((col>>8)&255)*k) << 8)
            | uint32_t((col&255)*k);
        Vec3 p[3] = {a, b, c};
        for (Vec3& v : p) {
            Vec3 d = v - camera;
            if (d.z < 0.1f) return;
            v = {W/2.0f + d.x*H/d.z, H/2.0f - d.y*H/d.z, 1.0f/d.z};
        }
        auto edge = [](Vec3 s, Vec3 t, float x, float y) {
            return (t.x-s.x)*(y-s.y) - (t.y-s.y)*(x-s.x);
        };
        float area = edge(p[0], p[1], p[2].x, p[2].y);
        if (std::fabs(area) < 1e-6f) return;
        int x0 = std::max(0, int(std::min({p[0].x, p[1].x, p[2].x})));
        int x1 = std::min(W-1, int(std::max({p[0].x, p[1].x, p[2].x})) + 1);
        int y0 = std::max(0, int(std::min({p[0].y, p[1].y, p[2].y})));
        int y1 = std::min(H-1, int(std::max({p[0].y, p[1].y, p[2].y})) + 1);
        for (int y = y0; y <= y1; ++y)
            for (int x = x0; x <= x1; ++x) {
                float u = edge(p[1], p[2], x+0.5f, y+0.5f) / area;
                float v = edge(p[2], p[0], x+0.5f, y+0.5f) / area;
                float t = 1 - u - v;
                if (u < 0 || v < 0 || t < 0) continue;
                float z = u*p[0].z + v*p[1].z + t*p[2].z;
                if (z > depth[y*W + x]) { depth[y*W + x] = z; color[y*W + x] = col; }
            }
    }
    void cube(Vec3 pos, float size, float angle, uint32_t c) {
        Vec3 v[8];
        for (int i = 0; i < 8; ++i) {
            float x = i&1 ? .5f : -.5f, y = i&2 ? .5f : -.5f, z = i&4 ? .5f : -.5f;
            v[i] = Vec3{x*std::cos(angle) + z*std::sin(angle), y,
                        -x*std::sin(angle) + z*std::cos(angle)}*size + pos;
        }
        const int q[6][4] = {{0,2,3,1},{4,5,7,6},{0,1,5,4},{2,6,7,3},{0,4,6,2},{1,3,7,5}};
        for (auto& f : q) {
            triangle(v[f[0]], v[f[1]], v[f[2]], c);
            triangle(v[f[0]], v[f[2]], v[f[3]], c);
        }
    }
    void sphere(Vec3 pos, float r, uint32_t c) {
        const int rings = 12, seg = 18;
        const float pi = 3.14159265f;
        auto at = [&](int i, int j) {
            float a = pi*i/rings, b = 2*pi*j/seg;
            return Vec3{std::sin(a)*std::cos(b), std::cos(a), std::sin(a)*std::sin(b)}*r + pos;
        };
        for (int i = 0; i < rings; ++i)
            for (int j = 0; j < seg; ++j) {
                triangle(at(i,j), at(i,j+1), at(i+1,j), c);
                triangle(at(i,j+1), at(i+1,j+1), at(i+1,j), c);
            }
    }
    // ---------- PHYSICS ----------
    void step(float dt) {
        for (Body& b : bodies) {
            b.vel.y -= 9.81f*dt;
            b.pos = b.pos + b.vel*dt;
            if (b.pos.y < b.radius) {
                b.pos.y = b.radius;
                b.vel.y = std::fabs(b.vel.y) > 0.5f ? std::fabs(b.vel.y)*0.6f : 0.0f;
                b.vel.x *= 0.98f; b.vel.z *= 0.98f;
            }
        }
        for (size_t i = 0; i < bodies.size(); ++i)
            for (size_t j = i+1; j < bodies.size(); ++j) {
                Body &a = bodies[i], &b = bodies[j];
                Vec3 d = b.pos - a.pos;
                float dist = std::sqrt(dot(d, d)), overlap = a.radius + b.radius - dist;
                if (overlap <= 0 || dist == 0) continue;
                Vec3 n = d*(1/dist);
                a.pos = a.pos - n*(overlap/2);
                b.pos = b.pos + n*(overlap/2);
                float rel = dot(b.vel - a.vel, n);
                if (rel >= 0) continue;
                a.vel = a.vel + n*(rel*0.9f);
                b.vel = b.vel - n*(rel*0.9f);
            }
    }
};
