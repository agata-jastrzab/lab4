#include <algorithm>
#include <cassert>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <vector>
using namespace std;

static double clamp(double x, double lo, double hi) {
    return max(lo, min(hi, x));
}

static double kmh(double ms) { return ms * 3.6; }

enum class DriveMode { Manual, Auto };

struct ShiftDecision {
    int targetGear; 
};

class Transmission {
public:
    Transmission(vector<double> gearRatios, double finalDrive, double efficiency = 0.92)
        : gears_(move(gearRatios)), finalDrive_(finalDrive), eff_(efficiency) {
        assert(!gears_.empty());
        for (double g : gears_) assert(g > 0.0);
        assert(finalDrive_ > 0.0);
        eff_ = clamp(eff_, 0.0, 1.0);
    }

    int gearCount() const { return (int)gears_.size(); }

    int clampGear(int g) const {
        return (int)clamp((double)g, 1.0, (double)gearCount());
    }
    double totalRatio(int gear) const {
        gear = clampGear(gear);
        return gears_[gear - 1] * finalDrive_;
    }

    double efficiency() const { return eff_; }

private:
    vector<double> gears_;
    double finalDrive_;
    double eff_;
};

class Engine {
public:
    Engine(double idleRpm, double redlineRpm, double maxTorqueNm)
        : idleRpm_(idleRpm), redlineRpm_(redlineRpm), maxTorqueNm_(maxTorqueNm) {}

    double idleRpm() const { return idleRpm_; }
    double redlineRpm() const { return redlineRpm_; }

    double torqueNm(double rpm, double throttle) const {
        throttle = clamp(throttle, 0.0, 1.0);
        rpm = max(rpm, idleRpm_);

        const double peakRpm = 4200.0;
        const double minRpm  = idleRpm_;
        const double maxRpm  = redlineRpm_;

        double shape = 0.0;
        if (rpm <= peakRpm) {
            shape = (rpm - minRpm) / (peakRpm - minRpm);
        } else {
            shape = 1.0 - (rpm - peakRpm) / (maxRpm - peakRpm);
        }
        shape = clamp(shape, 0.0, 1.0);

        const double base = 0.25; 
        return maxTorqueNm_ * (base + (1.0 - base) * shape) * throttle;
    }

private:
    double idleRpm_;
    double redlineRpm_;
    double maxTorqueNm_;
};

class Car; // forward

class ShiftPolicy {
public:
    virtual ~ShiftPolicy() = default;
    virtual ShiftDecision decide(const Car& car) = 0;
    virtual const char* name() const = 0;
};

class Car {
public:
    Car(Engine engine, Transmission trans)
        : engine_(move(engine)),
          trans_(move(trans)) {}

   
    double massKg = 1350.0;
    double wheelRadiusM = 0.31;

    
    double cRoll = 0.012;    
    double CdA = 0.62;        
    double rhoAir = 1.225;
    double g = 9.81;
    double drivetrainInertia = 1.06;

    DriveMode mode = DriveMode::Auto;
    int gear = 1;             
    double throttle = 1.0;      
    double speedMS = 0.0;       
    double rpm = 900.0;         

    const Engine& engine() const { return engine_; }
    int maxGear() const { return trans_.gearCount(); }

    void toggleMode() { mode = (mode == DriveMode::Auto) ? DriveMode::Manual : DriveMode::Auto; }

 
    void shiftUp()   { gear = trans_.clampGear(gear + 1); }
    void shiftDown() { gear = trans_.clampGear(gear - 1); }

  
    void setGear(int g) { gear = trans_.clampGear(g); }

   
    void update(double dt) {
        dt = max(0.0, dt);

        const double wheelOmega = (wheelRadiusM > 0.0) ? (speedMS / wheelRadiusM) : 0.0;

        const double ratio = trans_.totalRatio(gear);
        const double rpmFromWheels = (wheelOmega * ratio) * (60.0 / (2.0 * M_PI));
        rpm = max(engine_.idleRpm(), rpmFromWheels);

        if (rpm > engine_.redlineRpm()) rpm = engine_.redlineRpm();

        const double tqEng = engine_.torqueNm(rpm, throttle);
        const double tqWheel = tqEng * ratio * trans_.efficiency();
        const double F_eng = (wheelRadiusM > 0.0) ? (tqWheel / wheelRadiusM) : 0.0;


        const double F_roll = cRoll * massKg * g;
        const double F_drag = 0.5 * rhoAir * CdA * speedMS * speedMS;

        double F_net = F_eng - F_roll - F_drag;

        if (speedMS <= 0.01 && F_net < 0.0) F_net = 0.0;

        const double a = F_net / (massKg * drivetrainInertia);

        speedMS += a * dt;
        speedMS = max(0.0, speedMS);
    }

private:
    Engine engine_;
    Transmission trans_;
};

class SimpleAutoShiftPolicy : public ShiftPolicy {
public:
    SimpleAutoShiftPolicy(double upRpm, double downRpm)
        : upRpm_(upRpm), downRpm_(downRpm) {
        assert(downRpm_ < upRpm_);
    }

    ShiftDecision decide(const Car& car) override {
        int g = car.gear;

        if (car.rpm >= upRpm_ && g < car.maxGear()) return { g + 1 };
        if (car.rpm <= downRpm_ && g > 1)         return { g - 1 };

        return { g };
    }

    const char* name() const override { return "AUTO"; }

private:
    double upRpm_;
    double downRpm_;
};

class ManualShiftPolicy : public ShiftPolicy {
public:
    ShiftDecision decide(const Car& car) override { return { car.gear }; }
    const char* name() const override { return "MANUAL"; }
};

static void printStatus(const Car& car, const ShiftPolicy& policy) {
   cout << fixed << setprecision(1)
              << "Mode=" << policy.name()
              << " | Gear=" << car.gear
              << " | RPM=" << car.rpm
              << " | Speed=" << kmh(car.speedMS) << " km/h"
              << " | Throttle=" << setprecision(2) << car.throttle
              << "\n";
}

// test 
static double simulate0to100(Car car, ShiftPolicy& autoPolicy, double dt = 0.01) {
    car.mode = DriveMode::Auto;
    car.gear = 1;
    car.speedMS = 0.0;
    car.throttle = 1.0;

    double t = 0.0;
    double maxRpmSeen = 0.0;

    while (kmh(car.speedMS) < 100.0 && t < 60.0) {
        ShiftDecision d = autoPolicy.decide(car);
        car.setGear(d.targetGear);

        car.update(dt);

        maxRpmSeen = max(maxRpmSeen, car.rpm);
        t += dt;
    }

    assert(maxRpmSeen <= car.engine().redlineRpm() + 1e-6);

    return t;
}

int main() {
    Transmission trans({3.60, 2.19, 1.41, 1.12, 0.92, 0.76}, 3.70, 0.92);
    Engine engine(900.0, 6500.0, 260.0);

    Car car(engine, trans);

    SimpleAutoShiftPolicy autoPolicy( 6100.0,  2200.0);
    ManualShiftPolicy manualPolicy;

  
    {
      
        car.mode = DriveMode::Manual;
        car.gear = 1;
        car.shiftDown(); 
        assert(car.gear == 1);
        for (int i = 0; i < 100; i++) car.shiftUp();
        assert(car.gear == car.maxGear());
        cout << "[TEST] Manual bez luzu: OK\n";
    }
    {
        Car testCar(engine, trans);
        double t0100 = simulate0to100(testCar, autoPolicy);
        assert(t0100 > 5.0 && t0100 < 20.0);
        cout << "[TEST] 0-100 km/h (AUTO): " << fixed << setprecision(2) << t0100 << " s\n";
    }

   cout << "\nSterowanie:\n"
              << "  M - przelacz Auto/Manual\n"
              << "  A - bieg w gore (tylko Manual)\n"
              << "  Z - bieg w dol  (tylko Manual)\n"
              << "  T <0..1> - throttle (np. T 0.7)\n"
              << "  S <sec>  - symuluj (np. S 2)\n"
              << "  Q - wyjscie\n\n";

    car.mode = DriveMode::Auto;
    car.gear = 1;
    car.throttle = 1.0;

    ShiftPolicy* current = &autoPolicy;
    printStatus(car, *current);

    string cmd;
    while (true) {
        cout << "> ";
        if (!(cin >> cmd)) break;

        if (cmd == "Q" || cmd == "q") break;

        if (cmd == "M" || cmd == "m") {
            car.toggleMode();
            current = (car.mode == DriveMode::Auto) ? (ShiftPolicy*)&autoPolicy : (ShiftPolicy*)&manualPolicy;
        } else if ((cmd == "A" || cmd == "a") && car.mode == DriveMode::Manual) {
            car.shiftUp();
        } else if ((cmd == "Z" || cmd == "z") && car.mode == DriveMode::Manual) {
            car.shiftDown();
        } else if (cmd == "T" || cmd == "t") {
            double x; cin >> x;
            car.throttle = clamp(x, 0.0, 1.0);
        } else if (cmd == "S" || cmd == "s") {
            double sec; cin >> sec;
            sec = max(0.0, sec);
            const double dt = 0.01;
            int steps = (int)round(sec / dt);

            for (int i = 0; i < steps; i++) {
                if (car.mode == DriveMode::Auto) {
                    ShiftDecision d = autoPolicy.decide(car);
                    car.setGear(d.targetGear);
                }
                car.update(dt);
            }
        } else {
         cout << "Nieznana komenda.\n";
        }

        printStatus(car, *current);
    }

    return 0;
}
