// LIMO 3D 스캔 바이너리 PLY(reconstruct_from_bag.py --gl [--normals]) 전용 C++ OpenGL 3.3 뷰어
// 의존성: GLFW3, GLAD, GLM (기존 OpenGL_Study 프로젝트의 Libraries/Commons 구조와 동일)
// Linux 빌드 예시:
//   g++ -std=c++17 -O2 opengl_ply_viewer.cpp glad.c -I./include -lglfw -ldl -lGL -o opengl_ply_viewer
// 실행 예시:
//   ./opengl_ply_viewer scene.ply

#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

struct Vertex {
    glm::vec3 pos;
    glm::vec3 normal;
    glm::vec3 color;
};

struct MeshData {
    std::vector<Vertex> vertices;
    std::vector<uint32_t> indices;
    glm::vec3 center{0.0f};
    float radius{1.0f};
};

static size_t plyTypeSize(const std::string& t) {
    if (t == "char" || t == "uchar" || t == "int8" || t == "uint8") return 1;
    if (t == "short" || t == "ushort" || t == "int16" || t == "uint16") return 2;
    if (t == "int" || t == "uint" || t == "int32" || t == "uint32" || t == "float" || t == "float32") return 4;
    if (t == "double" || t == "float64") return 8;
    return 0;
}

static bool loadBinaryPly(const std::string& path, MeshData& out) {
    std::ifstream fp(path, std::ios::binary);
    if (!fp) {
        std::cerr << "[실패] PLY 파일을 열 수 없습니다: " << path << "\n";
        return false;
    }

    struct Prop { std::string name; std::string type; size_t offset; size_t size; };
    std::vector<Prop> vprops;
    size_t vcount = 0, fcount = 0, vstride = 0;
    std::string curElem, fmt;
    std::string fCountType = "uchar", fIdxType = "uint";

    std::string line;
    bool headerDone = false;
    while (std::getline(fp, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        std::istringstream iss(line);
        std::string tok;
        iss >> tok;
        if (tok == "format") {
            iss >> fmt;
        } else if (tok == "element") {
            iss >> curElem;
            if (curElem == "vertex") iss >> vcount;
            else if (curElem == "face") iss >> fcount;
        } else if (tok == "property" && curElem == "vertex") {
            std::string t, n;
            iss >> t >> n;
            size_t sz = plyTypeSize(t);
            vprops.push_back({n, t, vstride, sz});
            vstride += sz;
        } else if (tok == "property" && curElem == "face") {
            std::string listKw;
            iss >> listKw;
            if (listKw == "list") iss >> fCountType >> fIdxType;
        } else if (tok == "end_header") {
            headerDone = true;
            break;
        }
    }

    if (!headerDone || fmt != "binary_little_endian" || vcount == 0) {
        std::cerr << "[실패] binary_little_endian PLY 헤더 파싱 실패\n";
        return false;
    }

    int ox = -1, oy = -1, oz = -1;
    int onx = -1, ony = -1, onz = -1;
    int or_ = -1, og = -1, ob = -1;
    bool colorIsUchar = true;
    for (const auto& p : vprops) {
        if (p.name == "x") ox = static_cast<int>(p.offset);
        else if (p.name == "y") oy = static_cast<int>(p.offset);
        else if (p.name == "z") oz = static_cast<int>(p.offset);
        else if (p.name == "nx") onx = static_cast<int>(p.offset);
        else if (p.name == "ny") ony = static_cast<int>(p.offset);
        else if (p.name == "nz") onz = static_cast<int>(p.offset);
        else if (p.name == "red") { or_ = static_cast<int>(p.offset); colorIsUchar = (p.size == 1); }
        else if (p.name == "green") og = static_cast<int>(p.offset);
        else if (p.name == "blue") ob = static_cast<int>(p.offset);
    }
    if (ox < 0 || oy < 0 || oz < 0) return false;

    std::vector<uint8_t> vbuf(vcount * vstride);
    fp.read(reinterpret_cast<char*>(vbuf.data()), static_cast<std::streamsize>(vbuf.size()));

    auto readF32 = [&](size_t base, int off) {
        float val = 0.0f;
        std::memcpy(&val, vbuf.data() + base + off, sizeof(float));
        return val;
    };

    out.vertices.resize(vcount);
    glm::vec3 bmin(1e9f), bmax(-1e9f);
    bool hasNormals = (onx >= 0 && ony >= 0 && onz >= 0);
    bool hasColor = (or_ >= 0 && og >= 0 && ob >= 0);

    for (size_t i = 0; i < vcount; ++i) {
        size_t base = i * vstride;
        Vertex v;
        v.pos = {readF32(base, ox), readF32(base, oy), readF32(base, oz)};
        v.normal = hasNormals ? glm::vec3(readF32(base, onx), readF32(base, ony), readF32(base, onz))
                              : glm::vec3(0.0f);
        if (hasColor) {
            if (colorIsUchar) {
                v.color = {
                    vbuf[base + or_] / 255.0f,
                    vbuf[base + og] / 255.0f,
                    vbuf[base + ob] / 255.0f
                };
            } else {
                v.color = {readF32(base, or_), readF32(base, og), readF32(base, ob)};
            }
        } else {
            v.color = {0.78f, 0.78f, 0.78f};
        }
        bmin = glm::min(bmin, v.pos);
        bmax = glm::max(bmax, v.pos);
        out.vertices[i] = v;
    }

    out.indices.clear();
    out.indices.reserve(fcount * 3);
    size_t idxSz = plyTypeSize(fIdxType);
    for (size_t i = 0; i < fcount; ++i) {
        uint8_t n = 0;
        fp.read(reinterpret_cast<char*>(&n), 1);
        std::vector<uint32_t> poly(n);
        for (uint8_t k = 0; k < n; ++k) {
            uint32_t idx = 0;
            if (idxSz == 4) {
                fp.read(reinterpret_cast<char*>(&idx), 4);
            } else if (idxSz == 2) {
                uint16_t s = 0;
                fp.read(reinterpret_cast<char*>(&s), 2);
                idx = s;
            }
            poly[k] = idx;
        }
        for (uint8_t k = 1; k + 1 < n; ++k) {
            out.indices.push_back(poly[0]);
            out.indices.push_back(poly[k]);
            out.indices.push_back(poly[k + 1]);
        }
    }

    if (!hasNormals) {
        for (size_t i = 0; i + 2 < out.indices.size(); i += 3) {
            uint32_t i0 = out.indices[i], i1 = out.indices[i + 1], i2 = out.indices[i + 2];
            glm::vec3 fn = glm::cross(out.vertices[i1].pos - out.vertices[i0].pos,
                                      out.vertices[i2].pos - out.vertices[i0].pos);
            out.vertices[i0].normal += fn;
            out.vertices[i1].normal += fn;
            out.vertices[i2].normal += fn;
        }
        for (auto& v : out.vertices) {
            float len = glm::length(v.normal);
            v.normal = (len > 1e-6f) ? (v.normal / len) : glm::vec3(0.0f, 1.0f, 0.0f);
        }
    }

    out.center = 0.5f * (bmin + bmax);
    out.radius = std::max(0.25f, 0.5f * glm::length(bmax - bmin));
    std::cout << "[OpenGL C++] PLY 로드 완료: 꼭짓점 " << out.vertices.size()
              << ", 삼각형 " << (out.indices.size() / 3) << "\n";
    return true;
}

static const char* kMeshVS = R"(
#version 330 core
layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 aNormal;
layout (location = 2) in vec3 aColor;
uniform mat4 uModel, uView, uProj;
out vec3 vWorldPos, vNormal, vColor;
void main() {
    vec4 w = uModel * vec4(aPos, 1.0);
    vWorldPos = w.xyz;
    vNormal = mat3(transpose(inverse(uModel))) * aNormal;
    vColor = aColor;
    gl_Position = uProj * uView * w;
}
)";

static const char* kMeshFS = R"(
#version 330 core
in vec3 vWorldPos, vNormal, vColor;
uniform vec3 uCamPos;
uniform int uUseLighting;
out vec4 FragColor;
void main() {
    if (uUseLighting == 0) { FragColor = vec4(vColor, 1.0); return; }
    vec3 N = normalize(vNormal);
    vec3 V = normalize(uCamPos - vWorldPos);
    if (dot(N, V) < 0.0) N = -N;
    vec3 L1 = normalize(vec3(0.6, 1.0, 0.7));
    vec3 L2 = normalize(vec3(-0.7, 0.5, -0.5));
    float diff = max(dot(N, L1), 0.0) + 0.35 * max(dot(N, L2), 0.0);
    vec3 H = normalize(L1 + V);
    float spec = pow(max(dot(N, H), 0.0), 32.0) * 0.12;
    FragColor = vec4(clamp(vColor * (0.38 + 0.62 * diff) + vec3(spec), 0.0, 1.0), 1.0);
}
)";

static GLuint buildProgram(const char* vsSrc, const char* fsSrc) {
    auto compile = [](GLenum type, const char* src) {
        GLuint s = glCreateShader(type);
        glShaderSource(s, 1, &src, nullptr);
        glCompileShader(s);
        GLint ok = 0;
        glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
        if (!ok) {
            char log[1024];
            glGetShaderInfoLog(s, sizeof(log), nullptr, log);
            std::cerr << "Shader error: " << log << "\n";
        }
        return s;
    };
    GLuint vs = compile(GL_VERTEX_SHADER, vsSrc);
    GLuint fs = compile(GL_FRAGMENT_SHADER, fsSrc);
    GLuint prog = glCreateProgram();
    glAttachShader(prog, vs);
    glAttachShader(prog, fs);
    glLinkProgram(prog);
    glDeleteShader(vs);
    glDeleteShader(fs);
    return prog;
}

struct ViewerState {
    glm::vec3 target{0.0f};
    glm::vec3 fitCenter{0.0f};
    float fitRadius{1.0f};
    float yaw{0.45f}, pitch{0.32f}, dist{2.0f};
    bool useLighting{true}, wireframe{false};
    int dragMode{0}; // 0=none, 1=orbit, 2=pan
    double lastX{0.0}, lastY{0.0};
    int width{1280}, height{800};

    glm::vec3 eye() const {
        float cp = std::cos(pitch);
        return target + glm::vec3(dist * cp * std::sin(yaw), dist * std::sin(pitch), dist * cp * std::cos(yaw));
    }
    void resetCamera() {
        target = fitCenter;
        yaw = 0.45f; pitch = 0.32f;
        dist = std::max(0.6f, fitRadius * 2.4f);
    }
};

int main(int argc, char** argv) {
    std::string plyPath = (argc > 1) ? argv[1] : "scene.ply";
    MeshData mesh;
    if (!loadBinaryPly(plyPath, mesh)) return 1;

    if (!glfwInit()) return 1;
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_SAMPLES, 4);

    GLFWwindow* win = glfwCreateWindow(1280, 800, ("LIMO 3D Leak Viewer (OpenGL C++) - " + plyPath).c_str(), nullptr, nullptr);
    if (!win) { glfwTerminate(); return 1; }
    glfwMakeContextCurrent(win);
    glfwSwapInterval(1);
    if (!gladLoadGLLoader(reinterpret_cast<GLADloadproc>(glfwGetProcAddress))) return 1;

    glEnable(GL_DEPTH_TEST);
    glEnable(GL_MULTISAMPLE);

    ViewerState st;
    st.fitCenter = mesh.center;
    st.fitRadius = mesh.radius;
    st.resetCamera();
    glfwSetWindowUserPointer(win, &st);

    glfwSetFramebufferSizeCallback(win, [](GLFWwindow* w, int width, int height) {
        auto* s = static_cast<ViewerState*>(glfwGetWindowUserPointer(w));
        s->width = std::max(1, width); s->height = std::max(1, height);
        glViewport(0, 0, s->width, s->height);
    });
    glfwSetMouseButtonCallback(win, [](GLFWwindow* w, int btn, int act, int mods) {
        auto* s = static_cast<ViewerState*>(glfwGetWindowUserPointer(w));
        if (act == GLFW_PRESS) {
            glfwGetCursorPos(w, &s->lastX, &s->lastY);
            if (btn == GLFW_MOUSE_BUTTON_LEFT && !(mods & GLFW_MOD_SHIFT)) s->dragMode = 1;
            else s->dragMode = 2;
        } else if (act == GLFW_RELEASE) {
            s->dragMode = 0;
        }
    });
    glfwSetCursorPosCallback(win, [](GLFWwindow* w, double x, double y) {
        auto* s = static_cast<ViewerState*>(glfwGetWindowUserPointer(w));
        if (s->dragMode == 0) return;
        float dx = static_cast<float>(x - s->lastX), dy = static_cast<float>(y - s->lastY);
        s->lastX = x; s->lastY = y;
        if (s->dragMode == 1) {
            s->yaw -= dx * 0.007f;
            s->pitch = std::clamp(s->pitch + dy * 0.007f, -1.45f, 1.45f);
        } else {
            glm::vec3 fwd = glm::normalize(s->target - s->eye());
            glm::vec3 right = glm::normalize(glm::cross(fwd, glm::vec3(0, 1, 0)));
            glm::vec3 up = glm::cross(right, fwd);
            s->target += (-right * dx + up * dy) * (s->dist * 0.0018f);
        }
    });
    glfwSetScrollCallback(win, [](GLFWwindow* w, double, double yoff) {
        auto* s = static_cast<ViewerState*>(glfwGetWindowUserPointer(w));
        s->dist = std::clamp(s->dist * std::pow(0.88f, static_cast<float>(yoff)), 0.15f, 25.0f);
    });
    glfwSetKeyCallback(win, [](GLFWwindow* w, int key, int, int act, int) {
        auto* s = static_cast<ViewerState*>(glfwGetWindowUserPointer(w));
        if (act != GLFW_PRESS) return;
        if (key == GLFW_KEY_ESCAPE) glfwSetWindowShouldClose(w, GLFW_TRUE);
        else if (key == GLFW_KEY_L) s->useLighting = !s->useLighting;
        else if (key == GLFW_KEY_W) s->wireframe = !s->wireframe;
        else if (key == GLFW_KEY_R) s->resetCamera();
    });

    GLuint vao = 0, vbo = 0, ebo = 0;
    glGenVertexArrays(1, &vao);
    glGenBuffers(1, &vbo);
    glGenBuffers(1, &ebo);
    glBindVertexArray(vao);
    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(mesh.vertices.size() * sizeof(Vertex)), mesh.vertices.data(), GL_STATIC_DRAW);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ebo);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, static_cast<GLsizeiptr>(mesh.indices.size() * sizeof(uint32_t)), mesh.indices.data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex), reinterpret_cast<void*>(offsetof(Vertex, pos)));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex), reinterpret_cast<void*>(offsetof(Vertex, normal)));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex), reinterpret_cast<void*>(offsetof(Vertex, color)));
    glBindVertexArray(0);

    GLuint prog = buildProgram(kMeshVS, kMeshFS);
    GLint uModel = glGetUniformLocation(prog, "uModel");
    GLint uView = glGetUniformLocation(prog, "uView");
    GLint uProj = glGetUniformLocation(prog, "uProj");
    GLint uCam = glGetUniformLocation(prog, "uCamPos");
    GLint uLit = glGetUniformLocation(prog, "uUseLighting");

    while (!glfwWindowShouldClose(win)) {
        glClearColor(0.08f, 0.10f, 0.13f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        glPolygonMode(GL_FRONT_AND_BACK, st.wireframe ? GL_LINE : GL_FILL);

        glm::vec3 eye = st.eye();
        glm::mat4 model(1.0f);
        glm::mat4 view = glm::lookAt(eye, st.target, glm::vec3(0.0f, 1.0f, 0.0f));
        glm::mat4 proj = glm::perspective(glm::radians(45.0f), static_cast<float>(st.width) / st.height, 0.02f, 50.0f);

        glUseProgram(prog);
        glUniformMatrix4fv(uModel, 1, GL_FALSE, glm::value_ptr(model));
        glUniformMatrix4fv(uView, 1, GL_FALSE, glm::value_ptr(view));
        glUniformMatrix4fv(uProj, 1, GL_FALSE, glm::value_ptr(proj));
        glUniform3fv(uCam, 1, glm::value_ptr(eye));
        glUniform1i(uLit, st.useLighting ? 1 : 0);

        glBindVertexArray(vao);
        glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(mesh.indices.size()), GL_UNSIGNED_INT, nullptr);
        glfwSwapBuffers(win);
        glfwPollEvents();
    }

    glDeleteVertexArrays(1, &vao);
    glDeleteBuffers(1, &vbo);
    glDeleteBuffers(1, &ebo);
    glDeleteProgram(prog);
    glfwTerminate();
    return 0;
}
