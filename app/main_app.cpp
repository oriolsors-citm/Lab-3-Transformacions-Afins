#include "Validation.hpp"
#include <SDL3/SDL.h>
#include <SDL3/SDL_main.h>
#include <SDL3/SDL_opengl.h>
#include "imgui.h"
#include "imgui_impl_sdl3.h"
#include "imgui_impl_opengl3.h"
#include <algorithm>
#include <exception>
#include <type_traits>
#include <cmath>
#include <cstdio>
#include <string>

static bool vectorEdit(const char* label, Vec3& value,
                       const char* x = "x", const char* y = "y", const char* z = "z") {
    ImGui::SeparatorText(label);
    ImGui::PushID(label);
    bool changed = ImGui::InputDouble(x, &value.x, 0, 0, "%.8g");
    changed |= ImGui::InputDouble(y, &value.y, 0, 0, "%.8g");
    changed |= ImGui::InputDouble(z, &value.z, 0, 0, "%.8g");
    ImGui::PopID();
    return changed;
}

static bool quatEdit(Quat& quaternion) {
    ImGui::SeparatorText("Quaternió q = (s, x, y, z)");
    ImGui::PushID("quaternion");
    bool changed = ImGui::InputDouble("s", &quaternion.s, 0, 0, "%.8g");
    changed |= ImGui::InputDouble("x", &quaternion.x, 0, 0, "%.8g");
    changed |= ImGui::InputDouble("y", &quaternion.y, 0, 0, "%.8g");
    changed |= ImGui::InputDouble("z", &quaternion.z, 0, 0, "%.8g");
    ImGui::PopID();
    return changed;
}

template <typename Matrix>
static bool matrixTable(const char* label, Matrix& matrix, int size, bool editable) {
    ImGui::SeparatorText(label);
    bool changed = false;
    if (ImGui::BeginTable(label, size, ImGuiTableFlags_Borders)) {
        for (int i = 0; i < size; ++i) {
            ImGui::TableNextRow();
            for (int j = 0; j < size; ++j) {
                ImGui::TableSetColumnIndex(j);
                double value = matrix.At(i, j);
                if (value == 0) value = 0.0;
                if (editable) {
                    ImGui::PushID(i * size + j);
                    ImGui::SetNextItemWidth(-1);
                    if (ImGui::InputDouble("##valor", &value, 0, 0, "%.8g")) {
                        matrix.At(i, j) = value;
                        changed = true;
                    }
                    ImGui::PopID();
                } else {
                    ImGui::Text("%.9g", value);
                }
            }
        }
        ImGui::EndTable();
    }
    return changed;
}

static void showResult(Report& report, Input& input) {
    ImGui::TextColored(report.correct ? ImVec4(0.4f, 0.9f, 0.5f, 1) : ImVec4(1, 0.45f, 0.35f, 1),
        "Resultat: %s", report.correct ? "CORRECTE" : "REVISAR");
    if (!report.detail.empty()) ImGui::TextWrapped("%s", report.detail.c_str());

    std::visit([&](auto& value) {
        using T = std::decay_t<decltype(value)>;
        if constexpr (std::is_same_v<T, Matrix4x4>) {
            matrixTable("Matriu resultant", value, 4, false);
            if (ImGui::Button("Copia la matriu a l'entrada")) input.matrix = value;
        } else if constexpr (std::is_same_v<T, Matrix3x3>) {
            matrixTable("Bloc 3x3 resultant", value, 3, false);
        } else if constexpr (std::is_same_v<T, Quat>) {
            ImGui::Text("q = (%.9g, %.9g, %.9g, %.9g)", value.s, value.x, value.y, value.z);
        } else if constexpr (std::is_same_v<T, Vec3>) {
            ImGui::Text("(%.9g, %.9g, %.9g)", value.x, value.y, value.z);
        } else if constexpr (std::is_same_v<T, bool>) {
            ImGui::Text("IsAffine: %s", value ? "true" : "false");
        }
    }, report.result);
}

int main(int, char**) {
    if (!SDL_Init(SDL_INIT_VIDEO)) { std::fprintf(stderr, "%s\n", SDL_GetError()); return 1; }
#ifdef __APPLE__
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_FLAGS, SDL_GL_CONTEXT_FORWARD_COMPATIBLE_FLAG);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 2);
    const char* glsl = "#version 150";
#else
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 3);
    const char* glsl = "#version 330";
#endif
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_CORE);
    SDL_Window* window = SDL_CreateWindow("Lab 3 - Matemàtiques II - 2026", 1200, 850,
        SDL_WINDOW_OPENGL | SDL_WINDOW_RESIZABLE | SDL_WINDOW_HIGH_PIXEL_DENSITY);
    SDL_GLContext context = window ? SDL_GL_CreateContext(window) : nullptr;
    if (!context || !SDL_GL_MakeCurrent(window, context)) {
        std::fprintf(stderr, "%s\n", SDL_GetError());
        if (context) SDL_GL_DestroyContext(context);
        if (window) SDL_DestroyWindow(window);
        SDL_Quit(); return 1;
    }
    SDL_GL_SetSwapInterval(1);
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGui::GetIO().ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
    ImGui::GetIO().IniFilename = nullptr;

    ImGui::GetIO().Fonts->AddFontDefaultBitmap();
    ImGui::StyleColorsDark();
    const ImGuiStyle baseStyle = ImGui::GetStyle();
    float currentScale = 0;
    if (!ImGui_ImplSDL3_InitForOpenGL(window, context) || !ImGui_ImplOpenGL3_Init(glsl)) {
        std::fprintf(stderr, "No es poden inicialitzar els backends d'ImGui\n");
        ImGui::DestroyContext(); SDL_GL_DestroyContext(context);
        SDL_DestroyWindow(window); SDL_Quit(); return 1;
    }

    Input input = exampleInput(0);
    Report report;
    bool hasReport = false, running = true;
    int selected = 0, example = 0;
    const char* tasks[] = {
        "IsAffine", "TransformPoint", "TransformVector",
        "Translate", "Scale", "Rotate (matriu)", "Rotate (quaternió)",
        "FromTRS (matriu)", "FromTRS (quaternió)", "InverseTR", "InverseTRS",
        "GetTranslation", "GetRotation", "GetRotationQuat", "GetScale", "GetRotationScale",
        "SetTranslation", "SetRotation (matriu)", "SetRotation (quaternió)", "SetScale",
        "SetRotationScale", "SetTRS (matriu)", "SetTRS (quaternió)"
    };
    static_assert(IM_ARRAYSIZE(tasks) == static_cast<int>(Task::Count));
    const char* examples[] = {
        "Identitat", "TR: translació i gir de 90 graus", "TRS: escala no uniforme",
        "TRS: escala negativa", "TRS: escala nul·la", "Matriu no afí"
    };
    while (running) {
        SDL_Event event;
        while (SDL_PollEvent(&event)) {
            ImGui_ImplSDL3_ProcessEvent(&event);
            if (event.type == SDL_EVENT_QUIT || (event.type == SDL_EVENT_WINDOW_CLOSE_REQUESTED
                && event.window.windowID == SDL_GetWindowID(window))) running = false;
        }

        float scale = SDL_GetDisplayContentScale(SDL_GetDisplayForWindow(window));
        if (!std::isfinite(scale) || scale <= 0) scale = 1;

        scale = std::max(1.0f, std::round(scale));
        if (std::abs(scale - currentScale) > 0.001f) {
            ImGui::GetStyle() = baseStyle;
            ImGui::GetStyle().ScaleAllSizes(scale);
            ImGui::GetStyle().FontScaleDpi = scale;
            currentScale = scale;
        }
        ImGui_ImplOpenGL3_NewFrame(); ImGui_ImplSDL3_NewFrame(); ImGui::NewFrame();
        ImGui::SetNextWindowPos(ImVec2(0, 0));
        ImGui::SetNextWindowSize(ImGui::GetIO().DisplaySize);

        ImGui::Begin("Laboratori 3", nullptr, ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize
            | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoTitleBar);
        ImGui::TextUnformatted("Laboratori 3 · Transformacions afins · Tardor 2026");
        bool changed = ImGui::Combo("Operació", &selected, tasks, IM_ARRAYSIZE(tasks));
        ImGui::Combo("Exemple", &example, examples, IM_ARRAYSIZE(examples));
        ImGui::SameLine();
        if (ImGui::Button("Carrega exemple")) {
            input = exampleInput(example);
            changed = true;
        }

        const Task task = static_cast<Task>(selected);
        const bool fromTRS = task == Task::FromTRSMatrix || task == Task::FromTRSQuat;
        const bool setTRS = task == Task::SetTRSMatrix || task == Task::SetTRSQuat;
        if (ImGui::BeginTable("panells", 2, ImGuiTableFlags_Resizable)) {
            ImGui::TableNextColumn();
            ImGui::BeginChild("entrades", ImVec2(0, 0));
            ImGui::SeparatorText("Dades");
            if (task <= Task::TransformVector || task >= Task::InverseTR)
                changed |= matrixTable("Matriu H", input.matrix, 4, true);
            if (task == Task::TransformPoint) changed |= vectorEdit("Punt P", input.point);
            if (task == Task::TransformVector) changed |= vectorEdit("Vector v", input.vector);
            if (fromTRS || setTRS || task == Task::Translate || task == Task::SetTranslation)
                changed |= vectorEdit("Translació t", input.translation);
            if (usesQuaternion(task))
                changed |= quatEdit(input.quaternion);
            else if (fromTRS || setTRS || task == Task::RotateMatrix || task == Task::SetRotationMatrix)
                changed |= vectorEdit("Rotació Euler ZYX (graus)", input.euler, "Yaw (Z)", "Pitch (Y)", "Roll (X)");
            if (fromTRS || setTRS || task == Task::Scale || task == Task::SetScale)
                changed |= vectorEdit("Escala s", input.scale);
            if (task == Task::SetRotationScale)
                changed |= matrixTable("Bloc RS", input.rotationScale, 3, true);
            ImGui::EndChild();

            ImGui::TableNextColumn();
            ImGui::BeginChild("resultats", ImVec2(0, 0));
            if (changed) hasReport = false;
            if (ImGui::Button("Executa l'operació")) {
                try {
                    report = runTask(task, input);
                } catch (const std::exception& error) {
                    report = {{}, false, error.what()};
                }
                hasReport = true;
            }
            if (hasReport) showResult(report, input);
            ImGui::EndChild();
            ImGui::EndTable();
        }
        ImGui::End(); ImGui::Render();
        int width, height; SDL_GetWindowSizeInPixels(window, &width, &height);
        glViewport(0, 0, width, height); glClearColor(0.10f, 0.11f, 0.14f, 1); glClear(GL_COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData()); SDL_GL_SwapWindow(window);
    }
    ImGui_ImplOpenGL3_Shutdown(); ImGui_ImplSDL3_Shutdown(); ImGui::DestroyContext();
    SDL_GL_DestroyContext(context); SDL_DestroyWindow(window); SDL_Quit();
    return 0;
}
