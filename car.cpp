#include "raylib-cpp.hpp"
#include <array>
#include <cmath>
#include <algorithm>
#include <deque>

// =====================================================================
// ============================  PHYSICS  ===============================
// =====================================================================
// SI units: m, kg, s, N, rad.
// Body frame: x - forward, y - right (raylib's screen Y axis points down,
// so a positive angle = clockwise rotation = turning right).

struct TireParams {
    float r     = 0.31f;   // wheel radius [m]
    float J     = 1.2f;    // wheel moment of inertia [kg m^2]
    float mu    = 1.0f;    // friction coefficient
    float B     = 10.0f;   // Magic Formula: stiffness factor
    float C     = 1.4f;    // Magic Formula: shape factor
    float fRoll = 0.015f;  // rolling resistance coefficient
    float vEps  = 0.5f;    // low-speed regularization [m/s]
};

struct TireResult {
    float kappa   = 0.0f;  // longitudinal slip
    float tanSlip = 0.0f;  // tan(slip angle)
    float Fx = 0.0f, Fy = 0.0f;   // forces in wheel frame [N]
};

// Tire forces from combined slip (vx, vy - wheel center velocity in wheel frame)
inline TireResult tireForces(const TireParams& tp, float vx, float vy, float omega, float Fz){
    TireResult t;
    const float vref = std::max(std::fabs(vx), tp.vEps);
    t.kappa   = (omega*tp.r - vx) / vref;
    t.tanSlip = vy / vref;

    const float slip = std::hypot(t.kappa, t.tanSlip);
    if (slip > 1e-6f && Fz > 0.0f) {
        const float F0 = tp.mu * Fz * std::sin(tp.C * std::atan(tp.B * slip));
        t.Fx =  F0 * t.kappa   / slip;
        t.Fy = -F0 * t.tanSlip / slip;
    }
    return t;
}

struct CarParams {
    float m      = 1300.0f;  // mass [kg]
    float Iz     = 2000.0f;  // yaw moment of inertia [kg m^2]
    float a      = 1.2f;     // CG -> front axle [m]
    float b      = 1.4f;     // CG -> rear axle [m]
    float track  = 1.6f;     // track width [m]
    float h      = 0.5f;     // CG height (load transfer) [m]
    float g      = 9.81f;

    float kDrag  = 0.42f;    // aerodynamic drag: F = kDrag * v^2  (0.5*rho*Cd*A)

    float maxSteer  = 0.55f; // max wheel steering angle [rad]
    float steerRate = 2.0f;  // steering rate [rad/s]

    float driveTorque = 2400.0f; // max total drive torque at the wheels [N m]
    float maxPower    = 110e3f;  // max engine power [W] - limits torque at high wheel speeds
    float driveFront  = 0.0f;    // front share: 0 = RWD, 1 = FWD, 0.5 = AWD

    float brakeTorque     = 3500.0f; // max total brake torque [N m]
    float brakeFront      = 0.65f;   // front brake bias
    float handbrakeTorque = 1500.0f; // handbrake, per rear wheel [N m]

    TireParams tire;
};

struct CarInput {
    float throttle  = 0.0f;  // -1..1  (negative = reverse)
    float steer     = 0.0f;  // -1..1  (positive = right)
    float brake     = 0.0f;  //  0..1
    bool  handbrake = false;
};

struct WheelState {
    float px = 0.0f, py = 0.0f; // position in body frame relative to CG [m]
    float omega = 0.0f;         // spin rate [rad/s]
    float delta = 0.0f;         // steering angle [rad]
    float Fz    = 0.0f;         // normal load [N]
    TireResult tire;
};

class Car {
public:
    // Body state (world frame)
    float X = 0, Y = 0, psi = 0;   // position [m], heading [rad]
    float VX = 0, VY = 0, r = 0;   // velocity [m/s], yaw rate [rad/s]
    float steer = 0;               // "steering wheel" angle (before Ackermann geometry) [rad]

    std::array<WheelState, 4> wheels;  // 0 FL, 1 FR, 2 RL, 3 RR
    CarParams p;

    Car(float x0, float y0, float psi0, float speed0, CarParams params = CarParams{})
        : X{x0}, Y{y0}, psi{psi0}, p{params}
    {
        VX = speed0*std::cos(psi0);
        VY = speed0*std::sin(psi0);
        const float t2 = p.track/2;
        wheels[0].px =  p.a; wheels[0].py = -t2;
        wheels[1].px =  p.a; wheels[1].py =  t2;
        wheels[2].px = -p.b; wheels[2].py = -t2;
        wheels[3].px = -p.b; wheels[3].py =  t2;
        for (auto& w : wheels) w.omega = speed0 / p.tire.r;   // start without slip
    }

    void update(const CarInput& in, float frameDt){
        frameDt = std::min(frameDt, 0.05f);
        const int   n = std::max(1, (int)std::ceil(frameDt / DT_SUB));
        const float h = frameDt / n;
        for (int i = 0; i < n; ++i) step(in, h);
    }

    // Wheel position in world [m]
    void wheelWorld(int i, float& x, float& y) const {
        const float c = std::cos(psi), s = std::sin(psi);
        x = X + wheels[i].px*c - wheels[i].py*s;
        y = Y + wheels[i].px*s + wheels[i].py*c;
    }

    float speed() const { return std::hypot(VX, VY); }
    float forwardSpeed() const { return VX*std::cos(psi) + VY*std::sin(psi); }

private:
    static constexpr float DT_SUB = 1e-4f;  // internal substep
    float axF = 0, ayF = 0;                  // filtered body accelerations (for load transfer)

    void step(const CarInput& in, float dt){
        const float c = std::cos(psi), s = std::sin(psi);
        const float u =  VX*c + VY*s;     // body longitudinal velocity
        const float v = -VX*s + VY*c;     // body lateral velocity
        const float L = p.a + p.b;

        // --- Steering (rate-limited, smaller angle at high speed) ---
        const float target = std::clamp(in.steer, -1.0f, 1.0f) * p.maxSteer / (1.0f + std::fabs(u)/25.0f);
        steer += std::clamp(target - steer, -p.steerRate*dt, p.steerRate*dt);

        // Ackermann geometry: inner wheel steers more
        if (std::fabs(steer) > 1e-4f) {
            const float R = L / std::tan(steer);   // turn radius of the rear axle
            wheels[0].delta = std::atan(L / (R - wheels[0].py));
            wheels[1].delta = std::atan(L / (R - wheels[1].py));
        } else {
            wheels[0].delta = wheels[1].delta = 0.0f;
        }
        wheels[2].delta = wheels[3].delta = 0.0f;

        // --- Wheel loads (static + load transfer) ---
        const float Ff  = p.m*p.g*p.b/L - p.m*axF*p.h/L;          // front axle
        const float Fr  = p.m*p.g*p.a/L + p.m*axF*p.h/L;          // rear axle
        const float dFf = (p.m*p.b/L) * ayF * p.h / p.track;      // lateral transfer, front
        const float dFr = (p.m*p.a/L) * ayF * p.h / p.track;      // lateral transfer, rear
        wheels[0].Fz = std::max(0.0f, Ff/2 + dFf);
        wheels[1].Fz = std::max(0.0f, Ff/2 - dFf);
        wheels[2].Fz = std::max(0.0f, Fr/2 + dFr);
        wheels[3].Fz = std::max(0.0f, Fr/2 - dFr);

        // --- Wheel torques ---
        // Engine: constant torque, then constant power at higher speed (T = P / omega)
        const float omegaDriven = p.driveFront*0.5f*(std::fabs(wheels[0].omega) + std::fabs(wheels[1].omega))
                                + (1-p.driveFront)*0.5f*(std::fabs(wheels[2].omega) + std::fabs(wheels[3].omega));
        const float Tmax   = std::min(p.driveTorque, p.maxPower / std::max(omegaDriven, 1.0f));
        const float Tdrive = std::clamp(in.throttle, -1.0f, 1.0f) * Tmax;
        const float brake  = std::clamp(in.brake, 0.0f, 1.0f) * p.brakeTorque;
        const float Td[4] = { Tdrive*p.driveFront/2, Tdrive*p.driveFront/2,
                              Tdrive*(1-p.driveFront)/2, Tdrive*(1-p.driveFront)/2 };
        const float hb = in.handbrake ? p.handbrakeTorque : 0.0f;
        const float Tb[4] = { brake*p.brakeFront/2, brake*p.brakeFront/2,
                              brake*(1-p.brakeFront)/2 + hb, brake*(1-p.brakeFront)/2 + hb };

        // --- Wheels ---
        float sumFx = 0, sumFy = 0, sumMz = 0;   // in body frame
        for (int i = 0; i < 4; ++i) {
            WheelState& w = wheels[i];

            // wheel point velocity: v_body + r x p
            const float vxb = u - r*w.py;
            const float vyb = v + r*w.px;

            // to wheel frame (rotate by -delta)
            const float cd = std::cos(w.delta), sd = std::sin(w.delta);
            const float vx =  vxb*cd + vyb*sd;
            const float vy = -vxb*sd + vyb*cd;

            w.tire = tireForces(p.tire, vx, vy, w.omega, w.Fz);

            // tire forces to body frame
            const float Fxb = w.tire.Fx*cd - w.tire.Fy*sd;
            const float Fyb = w.tire.Fx*sd + w.tire.Fy*cd;
            sumFx += Fxb;
            sumFy += Fyb;
            sumMz += w.px*Fyb - w.py*Fxb;

            // wheel spin dynamics
            const float Troll = p.tire.fRoll * w.Fz * p.tire.r * std::tanh(w.omega*p.tire.r / 0.1f);
            w.omega += (Td[i] - p.tire.r*w.tire.Fx - Troll) / p.tire.J * dt;

            // brake: dry friction, can lock the wheel
            const float dOm = Tb[i] / p.tire.J * dt;
            if (std::fabs(w.omega) <= dOm) w.omega = 0.0f;
            else                           w.omega -= std::copysign(dOm, w.omega);
        }

        // --- Body ---
        const float spd = std::hypot(VX, VY);
        const float FXw = sumFx*c - sumFy*s - p.kDrag*spd*VX;
        const float FYw = sumFx*s + sumFy*c - p.kDrag*spd*VY;

        const float aX = FXw / p.m;
        const float aY = FYw / p.m;
        const float dr = sumMz / p.Iz;

        // Semi-implicit Euler
        VX += aX*dt;  VY += aY*dt;  r += dr*dt;
        X  += VX*dt;  Y  += VY*dt;  psi += r*dt;

        // Acceleration in body frame (~50 ms filter, prevents load chatter)
        const float ax =  aX*c + aY*s;
        const float ay = -aX*s + aY*c;
        const float k  = dt / 0.05f;
        axF += (ax - axF)*k;
        ayF += (ay - ayF)*k;
    }
};

// =====================================================================
// ==========================  END OF PHYSICS  =========================
// =====================================================================

struct SkidPoint {
    Vector2 p;          // [m], world
    float   intensity;  // 0..1
    bool    connected;  // connect to the previous point
};

static Vector2 rot(Vector2 v, float a){ return { v.x*cosf(a) - v.y*sinf(a), v.x*sinf(a) + v.y*cosf(a) }; }

int main() {
    Car car{0, 0, 0, 0};   // start at rest

    const float PX_PER_M  = 30.0f;    // drawing scale [px/m]
    const float SKID_SLIP_MIN = 0.2f; // skid marks above this slip
    const float SKID_STEP     = 0.05f;
    const size_t SKID_MAX     = 8000; // per wheel
    const char* wheelNames[4] = {"FL", "FR", "RL", "RR"};

    std::array<std::deque<SkidPoint>, 4> skids;
    std::array<bool, 4> wasSkidding{};
    bool showForces = true;

    raylib::Window window(800, 450, "raylib-cpp - 4-wheel vehicle dynamics");
    window.SetFullscreen(true);
    SetTargetFPS(60);

    Camera2D camera = { 0 };
    camera.offset = (Vector2){ (float)GetScreenWidth()/2, (float)GetScreenHeight()/2 };
    camera.zoom = 1.0f;

    while (!window.ShouldClose())
    {
        // ---------------- Inputs ----------------
        CarInput in;
        if (IsKeyDown(KEY_W)) in.throttle += 1.0f;
        if (IsKeyDown(KEY_S)) in.throttle -= 0.5f;   // reverse
        if (IsKeyDown(KEY_D)) in.steer += 1.0f;
        if (IsKeyDown(KEY_A)) in.steer -= 1.0f;
        if (IsKeyDown(KEY_SPACE)) in.brake = 1.0f;
        in.handbrake = IsKeyDown(KEY_LEFT_SHIFT);

        if (IsKeyPressed(KEY_ONE))   car.p.driveFront = 0.0f;   // RWD
        if (IsKeyPressed(KEY_TWO))   car.p.driveFront = 1.0f;   // FWD
        if (IsKeyPressed(KEY_THREE)) car.p.driveFront = 0.5f;   // AWD
        if (IsKeyPressed(KEY_F))     showForces = !showForces;
        if (IsKeyPressed(KEY_C))     for (auto& d : skids) d.clear();
        if (IsKeyPressed(KEY_R))     { CarParams keep = car.p; car = Car{0, 0, 0, 0, keep}; for (auto& d : skids) d.clear(); }

        camera.zoom = std::clamp(camera.zoom * (1.0f + 0.1f*GetMouseWheelMove()), 0.2f, 4.0f);

        car.update(in, GetFrameTime());

        // ---------------- Skid marks ----------------
        for (int i = 0; i < 4; ++i) {
            const auto& t = car.wheels[i].tire;
            const float slip = std::hypot(t.kappa, t.tanSlip);
            const bool skidding = slip > SKID_SLIP_MIN && car.wheels[i].Fz > 0.0f;
            if (skidding) {
                Vector2 pM; car.wheelWorld(i, pM.x, pM.y);
                const float intensity = std::min(1.0f, (slip - SKID_SLIP_MIN) / 0.8f);
                auto& d = skids[i];
                if (!wasSkidding[i] || d.empty() || Vector2Distance(d.back().p, pM) > SKID_STEP) {
                    d.push_back({pM, intensity, wasSkidding[i] && !d.empty()});
                    if (d.size() > SKID_MAX) d.pop_front();
                }
            }
            wasSkidding[i] = skidding;
        }

        const Vector2 carPx = { car.X*PX_PER_M, car.Y*PX_PER_M };
        camera.target = carPx;

        BeginDrawing();
        window.ClearBackground(raylib::Color::RayWhite());

        BeginMode2D(camera);
        {
            // 5 m grid
            const float grid  = 5.0f * PX_PER_M;
            const float halfW = GetScreenWidth()/(2.0f*camera.zoom) + grid;
            const float halfH = GetScreenHeight()/(2.0f*camera.zoom) + grid;
            const float lw = 1.0f / camera.zoom;
            for (float gx = std::floor((carPx.x - halfW)/grid)*grid; gx < carPx.x + halfW; gx += grid)
                DrawLineEx({gx, carPx.y - halfH}, {gx, carPx.y + halfH}, lw, LIGHTGRAY);
            for (float gy = std::floor((carPx.y - halfH)/grid)*grid; gy < carPx.y + halfH; gy += grid)
                DrawLineEx({carPx.x - halfW, gy}, {carPx.x + halfW, gy}, lw, LIGHTGRAY);

            DrawLineEx({-100000, 0}, {100000, 0}, 2*lw, RED);   // X axis
            DrawLineEx({0, -100000}, {0, 100000}, 2*lw, GREEN); // Y axis

            // Skid marks
            const float tireW = 0.22f * PX_PER_M;
            for (const auto& d : skids) {
                for (size_t i = 1; i < d.size(); ++i) {
                    if (!d[i].connected) continue;
                    const unsigned char gcol = (unsigned char)(190.0f - 150.0f*d[i].intensity);
                    const Color col = {gcol, gcol, gcol, 255};
                    const Vector2 a = Vector2Scale(d[i-1].p, PX_PER_M);
                    const Vector2 b = Vector2Scale(d[i].p,   PX_PER_M);
                    DrawLineEx(a, b, tireW, col);
                    DrawCircleV(b, tireW*0.5f, col);
                }
            }

            // Body (4.4 x 1.8 m rectangle, centered at mid-wheelbase)
            const float bodyL = 4.4f*PX_PER_M, bodyW = 1.8f*PX_PER_M;
            const Vector2 bodyCenter = Vector2Add(carPx, rot({(car.p.a - car.p.b)/2*PX_PER_M, 0}, car.psi));
            DrawRectanglePro({bodyCenter.x, bodyCenter.y, bodyL, bodyW}, {bodyL/2, bodyW/2}, car.psi*RAD2DEG, Fade(SKYBLUE, 0.6f));
            // front of the car
            const Vector2 nose = Vector2Add(bodyCenter, rot({bodyL/2, 0}, car.psi));
            DrawCircleV(nose, 0.15f*PX_PER_M, DARKBLUE);

            // Wheels
            for (int i = 0; i < 4; ++i) {
                const auto& w = car.wheels[i];
                Vector2 wp; car.wheelWorld(i, wp.x, wp.y); wp = Vector2Scale(wp, PX_PER_M);
                const float len = 2*car.p.tire.r*PX_PER_M;
                const bool sliding = std::hypot(w.tire.kappa, w.tire.tanSlip) > SKID_SLIP_MIN;
                DrawRectanglePro({wp.x, wp.y, len, tireW}, {len/2, tireW/2}, (car.psi + w.delta)*RAD2DEG,
                                 sliding ? MAROON : DARKGRAY);

                if (showForces) {
                    // tire force in world, 1 m per 2000 N
                    const Vector2 Fw = rot(rot({w.tire.Fx, w.tire.Fy}, w.delta), car.psi);
                    DrawLineEx(wp, Vector2Add(wp, Vector2Scale(Fw, PX_PER_M/2000.0f)), 3*lw, ORANGE);
                }
            }

            // CG and velocity (1 m per 5 m/s)
            DrawCircleV(carPx, 4*lw, BLACK);
            DrawLineEx(carPx, Vector2Add(carPx, Vector2Scale({car.VX, car.VY}, PX_PER_M/5.0f)), 3*lw, BLUE);
        }
        EndMode2D();

        // ---------------- HUD ----------------
        const int fs = 24, dy = 30;
        int yText = 15;
        const char* mode = car.p.driveFront == 0.0f ? "RWD" : (car.p.driveFront == 1.0f ? "FWD" : "AWD");
        DrawText(TextFormat("v = %.0f km/h   steer = %.1f deg   drive: %s", car.speed()*3.6f, car.steer*RAD2DEG, mode),
                 15, yText, fs, BLACK); yText += dy;
        DrawText(TextFormat("yaw rate = %.1f deg/s", car.r*RAD2DEG), 15, yText, fs, BLACK); yText += dy + 6;
        for (int i = 0; i < 4; ++i) {
            const auto& w = car.wheels[i];
            const bool sliding = std::hypot(w.tire.kappa, w.tire.tanSlip) > SKID_SLIP_MIN;
            DrawText(TextFormat("%s  kappa=%6.3f  alpha=%6.1f deg  Fz=%5.0f N", wheelNames[i],
                                w.tire.kappa, std::atan(w.tire.tanSlip)*RAD2DEG, w.Fz),
                     15, yText, fs, sliding ? MAROON : DARKGRAY);
            yText += dy;
        }
        if (in.brake > 0)   DrawText("BRAKE", 15, yText + 6, fs, RED);
        if (in.handbrake)   DrawText("HANDBRAKE", 150, yText + 6, fs, RED);

        DrawText("W/S: throttle/reverse  A/D: steer  SPACE: brake  SHIFT: handbrake  1/2/3: RWD/FWD/AWD  F: forces  C: skid marks  R: reset  mouse wheel: zoom",
                 15, GetScreenHeight() - 15 - 20, 20, DARKGRAY);

        EndDrawing();
    }

    return 0;
}