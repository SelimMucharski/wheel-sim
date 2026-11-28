#include "raylib-cpp.hpp"
#include <array>
#include <cmath>
#include <algorithm>
#include <iostream>
#include <deque>

// Skid mark point (in meters, world frame)
struct SkidPoint {
    Vector2 p;
    float   intensity;   // 0..1, how hard the tire is sliding
    bool    connected;   // connect to the previous point?
};

// Physical parameters (SI units: m, kg, s, N, rad)
struct WheelParams {
    float m     = 300.0f;  // mass carried by the wheel [kg]
    float Iz    = 50.0f;   // moment of inertia about Z (in-plane rotation) [kg m^2]
    float J     = 1.2f;    // wheel moment of inertia about its spin axis [kg m^2]
    float r     = 0.3f;    // wheel radius [m]
    float g     = 9.81f;   // gravity [m/s^2]

    // Tire: simplified Magic Formula  F = mu*Fz*sin(C*atan(B*s))
    float mu    = 1.0f;    // friction coefficient
    float B     = 10.0f;   // stiffness factor
    float C     = 1.4f;    // shape factor (at large slip the force drops to ~80% of peak)

    float trail = 0.03f;   // lateral force lever arm behind contact center (self-aligning moment) [m]
    float cYaw  = 20.0f;   // yaw damping [N m s/rad]
    float fRoll = 0.015f;  // rolling resistance coefficient
    float vEps  = 0.5f;    // low-speed regularization [m/s]
};

class Wheel{
public:
    using State = std::array<float, 8>; // X, Y, Theta, Alpha, dX, dY, dTheta, dAlpha
    using Input = std::array<float, 3>; // Tau_theta (torque about Z), Tau_alpha (wheel drive torque), Tau_brake (brake torque, >= 0)

    struct TireOutput {
        float kappa;     // longitudinal slip
        float tanSlip;   // tan(slip angle)
        float Fx, Fy;    // forces in wheel frame [N]
        float Mz;        // self-aligning moment [N m]
    };

private:
    State state_;
    WheelParams p_;
    TireOutput last_{};

    static constexpr float DT_SUB = 1e-4f;   // internal substep (wheel spin equation is stiff)

    TireOutput tire(const State& s) const {
        const float c  = std::cos(s[2]);
        const float sn = std::sin(s[2]);

        // 1. Wheel center velocity in wheel frame (x - along the wheel, y - sideways)
        const float vx =  s[4]*c + s[5]*sn;
        const float vy = -s[4]*sn + s[5]*c;

        // 2. Slips
        const float vref    = std::max(std::fabs(vx), p_.vEps);
        const float kappa   = (s[7]*p_.r - vx) / vref;   // longitudinal
        const float tanSlip = vy / vref;                  // lateral (tan of slip angle)

        // 3. Forces - combined slip: one magnitude, direction follows the slip
        const float Fz   = p_.m * p_.g;
        const float slip = std::hypot(kappa, tanSlip);
        float Fx = 0.0f, Fy = 0.0f;
        if (slip > 1e-6f) {
            const float F0 = p_.mu * Fz * std::sin(p_.C * std::atan(p_.B * slip));
            Fx =  F0 * kappa   / slip;
            Fy = -F0 * tanSlip / slip;   // opposes lateral motion
        }

        // Lateral force acts slightly behind contact center -> turns wheel toward its motion
        const float Mz = -p_.trail * Fy * (vx >= 0.0f ? 1.0f : -1.0f);

        return {kappa, tanSlip, Fx, Fy, Mz};
    }

    void step(const Input& u, float dt){
        const TireOutput f = tire(state_);

        // Tire forces to world frame
        const float c  = std::cos(state_[2]);
        const float sn = std::sin(state_[2]);
        const float FX = f.Fx*c - f.Fy*sn;
        const float FY = f.Fx*sn + f.Fy*c;

        // Rolling resistance (smooth sign to avoid chatter at omega ~ 0)
        const float Troll = p_.fRoll * p_.m * p_.g * p_.r * std::tanh(state_[7] * p_.r / 0.1f);

        // Accelerations
        const float ddX     = FX / p_.m;
        const float ddY     = FY / p_.m;
        const float ddTheta = (u[0] + f.Mz - p_.cYaw*state_[6]) / p_.Iz;
        const float ddAlpha = (u[1] - p_.r*f.Fx - Troll) / p_.J;

        // Semi-implicit Euler: velocities first, then positions
        state_[4] += ddX     * dt;
        state_[5] += ddY     * dt;
        state_[6] += ddTheta * dt;
        state_[7] += ddAlpha * dt;

        // Brake: dry friction, always opposes rotation.
        // If it would stop the wheel this step, the wheel locks (omega = 0) instead of reversing.
        const float dOmegaBrake = std::max(u[2], 0.0f) / p_.J * dt;
        if (std::fabs(state_[7]) <= dOmegaBrake) state_[7] = 0.0f;
        else                                     state_[7] -= std::copysign(dOmegaBrake, state_[7]);

        for(int i = 0; i < 4; ++i){
            state_[i] += state_[i+4] * dt;
        }
    }

public:
    Wheel(State initState = State{}, WheelParams params = WheelParams{})
        : state_{initState}, p_{params} {}

    void update(Input input){
        const float frame = std::min(GetFrameTime(), 0.05f);   // guard against long frames (e.g. window dragged)
        const int   n     = std::max(1, (int)std::ceil(frame / DT_SUB));
        const float h     = frame / n;

        for(int i = 0; i < n; ++i){
            step(input, h);
        }
        last_ = tire(state_);
    }

    State getState() const { return state_; }
    TireOutput getTire() const { return last_; }
    const WheelParams& params() const { return p_; }
};

int main() {
    // X, Y [m], Theta, Alpha [rad], dX, dY [m/s], dTheta, dAlpha [rad/s]
    // dAlpha = 10/0.3 -> wheel rolls without longitudinal slip but slides sideways
    Wheel wheel{{50, 30, 0, 0, 10, 30, 0, 10.0f/0.3f}};

    const float PX_PER_M   = 60.0f;   // drawing scale [px/m]
    const float TAU_DRIVE  = 600.0f;  // [N m]  W / S
    const float TAU_YAW    = 300.0f;  // [N m]  A / D
    const float TAU_BRAKE  = 1500.0f; // [N m]  space (more than mu*Fz*r ~ 880 N m -> wheel locks)

    // Skid marks
    const float SKID_SLIP_MIN = 0.2f;    // above this slip (near force peak) the tire starts sliding
    const float SKID_STEP     = 0.05f;   // distance between recorded points [m]
    const size_t SKID_MAX     = 20000;   // point limit (oldest are dropped)
    std::deque<SkidPoint> skids;
    bool wasSkidding = false;

    int screenWidth = 800;
    int screenHeight = 450;

    raylib::Window window(screenWidth, screenHeight, "raylib-cpp - wheel dynamics");
    window.SetFullscreen(true);

    SetTargetFPS(60);

    Camera2D camera = { 0 };
    camera.offset = (Vector2){ (float)GetScreenWidth()/2, (float)GetScreenHeight()/2 };
    camera.target = (Vector2){0, 0};
    camera.zoom = 1.0f;

    while (!window.ShouldClose())
    {
        // Inputs: torque about Z (A/D) and wheel drive torque (W/S)
        float tauTheta = 0.0f, tauAlpha = 0.0f;
        if (IsKeyDown(KEY_W)) tauAlpha += TAU_DRIVE;
        if (IsKeyDown(KEY_S)) tauAlpha -= TAU_DRIVE;
        if (IsKeyDown(KEY_D)) tauTheta += TAU_YAW;
        if (IsKeyDown(KEY_A)) tauTheta -= TAU_YAW;

        const float tauBrake = IsKeyDown(KEY_SPACE) ? TAU_BRAKE : 0.0f;

        wheel.update({tauTheta, tauAlpha, tauBrake});

        const auto s = wheel.getState();
        const auto t = wheel.getTire();

        // Record skid marks when total slip exceeds the threshold
        const float slip = std::hypot(t.kappa, t.tanSlip);
        const bool skidding = slip > SKID_SLIP_MIN;
        if (skidding) {
            const Vector2 pM = {s[0], s[1]};
            const float intensity = std::min(1.0f, (slip - SKID_SLIP_MIN) / 0.8f);
            if (!wasSkidding || skids.empty() || Vector2Distance(skids.back().p, pM) > SKID_STEP) {
                skids.push_back({pM, intensity, wasSkidding && !skids.empty()});
                if (skids.size() > SKID_MAX) skids.pop_front();
            }
        }
        wasSkidding = skidding;
        if (IsKeyPressed(KEY_C)) skids.clear();

        Vector2 wheelPos = { s[0]*PX_PER_M, s[1]*PX_PER_M };
        camera.target = wheelPos;   // camera follows the wheel

        BeginDrawing();

        window.ClearBackground(raylib::Color::RayWhite());
        BeginMode2D(camera);
            // 5 m grid so motion is visible
            const float grid = 5.0f * PX_PER_M;
            const float halfW = GetScreenWidth()/2.0f + grid, halfH = GetScreenHeight()/2.0f + grid;
            for (float gx = std::floor((wheelPos.x - halfW)/grid)*grid; gx < wheelPos.x + halfW; gx += grid)
                DrawLine((int)gx, (int)(wheelPos.y - halfH), (int)gx, (int)(wheelPos.y + halfH), LIGHTGRAY);
            for (float gy = std::floor((wheelPos.y - halfH)/grid)*grid; gy < wheelPos.y + halfH; gy += grid)
                DrawLine((int)(wheelPos.x - halfW), (int)gy, (int)(wheelPos.x + halfW), (int)gy, LIGHTGRAY);

            DrawLineEx({-100000, 0}, {100000, 0}, 2, RED);   // X axis
            DrawLineEx({0, -100000}, {0, 100000}, 2, GREEN); // Y axis

            // Skid marks (under the wheel)
            const float tireWidth = 0.25f;   // tire width [m]
            for (size_t i = 1; i < skids.size(); ++i) {
                if (!skids[i].connected) continue;
                const Vector2 a = Vector2Scale(skids[i-1].p, PX_PER_M);
                const Vector2 b = Vector2Scale(skids[i].p,   PX_PER_M);
                // Opaque color (no overlap buildup): light gray to almost black
                const unsigned char g = (unsigned char)(190.0f - 150.0f*skids[i].intensity);
                const Color col = {g, g, g, 255};
                DrawLineEx(a, b, tireWidth*PX_PER_M, col);
                DrawCircleV(b, tireWidth*PX_PER_M*0.5f, col);   // smooth joints
            }

            {
                Vector2 wheelDir = {cosf(s[2]), sinf(s[2])};

                // Wheel as rectangle (diameter x tire width)
                const float len = 2.0f*wheel.params().r*PX_PER_M, wid = tireWidth*PX_PER_M;
                DrawRectanglePro({wheelPos.x, wheelPos.y, len, wid}, {len/2, wid/2}, s[2]*RAD2DEG, DARKGRAY);
                DrawCircleV(wheelPos, 4, BLACK);

                Vector2 speedDir = {s[4]*PX_PER_M*0.2f, s[5]*PX_PER_M*0.2f};
                Vector2 x_axis = Vector2Add(wheelPos, Vector2Scale(wheelDir, 80));
                Vector2 y_axis = Vector2Add(wheelPos, Vector2Scale(Vector2Rotate(wheelDir, PI/2), 80));
                Vector2 speed_vector = Vector2Add(wheelPos, speedDir);

                // Tire force (world), scale 1 px per 20 N
                const float c = cosf(s[2]), sn = sinf(s[2]);
                Vector2 F = {(t.Fx*c - t.Fy*sn)/20.0f, (t.Fx*sn + t.Fy*c)/20.0f};

                DrawLineEx(wheelPos, x_axis, 3, RED);
                DrawLineEx(wheelPos, y_axis, 3, GREEN);
                DrawLineEx(wheelPos, speed_vector, 3, BLUE);
                DrawLineEx(wheelPos, Vector2Add(wheelPos, F), 3, ORANGE);
            }

        EndMode2D();

        const int fs = 28, dy = 34;
        DrawText(TextFormat("v = %.1f m/s   omega = %.1f rad/s", std::hypot(s[4], s[5]), s[7]), 15, 15, fs, BLACK);
        DrawText(TextFormat("kappa = %.3f   alpha = %.1f deg", t.kappa, std::atan(t.tanSlip)*RAD2DEG), 15, 15+dy, fs, BLACK);
        DrawText(TextFormat("Fx = %.0f N   Fy = %.0f N   Mz = %.0f Nm", t.Fx, t.Fy, t.Mz), 15, 15+2*dy, fs, BLACK);
        DrawText(skidding ? "SLIDING" : "", 15, 15+3*dy, fs, MAROON);
        if (tauBrake > 0.0f) DrawText("BRAKE", 220, 15+3*dy, fs, RED);
        DrawText("W/S: wheel torque   A/D: torque about Z   SPACE: brake   C: clear skid marks", 15, GetScreenHeight()-15-fs, fs, DARKGRAY);

        EndDrawing();
    }

    return 0;
}