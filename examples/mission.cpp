#include <fieldfleet/behavior.hpp>

#include <iostream>

namespace behavior = fieldfleet::behavior;

namespace {

using namespace behavior;

constexpr Position home{0, 0, 0};
constexpr Position approach{0, 0, 10};
constexpr Position first_site{12, 8, 10};
constexpr Position second_site{16, 8, 10};

Telemetry sample(double time_s, Position position, bool on_ground = false) {
    Telemetry telemetry;
    telemetry.time_s = time_s;
    telemetry.position = position;
    telemetry.on_ground = on_ground;
    return telemetry;
}

void tick(Mission& mission, const Telemetry& telemetry, const Events& events = {}) {
    const Update update = mission.step(telemetry, events);
    if (update.transition) {
        const Transition& transition = *update.transition;
        std::cout << "t=" << telemetry.time_s << "s " << to_string(transition.from) << " -> "
                  << to_string(transition.to) << " (" << to_string(transition.reason) << ") | "
                  << to_string(update.command.action);
        if (update.command.task_id) {
            std::cout << " task=" << *update.command.task_id;
        }
        if (update.command.target) {
            const Position& target = *update.command.target;
            std::cout << " target=(" << target.x_m << ',' << target.y_m << ',' << target.z_m << ')';
        }
        std::cout << '\n';
    }
}

bool nominal() {
    std::cout << "Nominal survey (drone 0)\n";
    Config config;
    config.home = home;
    Mission mission{config};
    tick(mission, sample(0, home, true), Events{Assignment{0, first_site}, {}, false});
    tick(mission, sample(1, approach));
    tick(mission, sample(2, first_site));
    tick(mission, sample(3, first_site), Events{{}, 0, false});
    tick(mission, sample(4, first_site), Events{Assignment{1, second_site}, {}, false});
    tick(mission, sample(5, second_site));
    tick(mission, sample(6, second_site), Events{{}, 1, false});
    tick(mission, sample(16, second_site));
    tick(mission, sample(17, approach));
    tick(mission, sample(18, home, true));
    return mission.state() == State::landed;
}

bool contingency() {
    std::cout << "\nContingency survey (drone 1)\n";
    Config config;
    config.drone_id = 1;
    config.home = home;
    Mission mission{config};
    tick(mission, sample(0, home, true), Events{Assignment{0, first_site}, {}, false});
    tick(mission, sample(1, approach));

    auto route_lost = sample(2, {4, 3, 10});
    route_lost.mission_route_available = false;
    tick(mission, route_lost);
    tick(mission, sample(4, {4, 3, 10}));
    tick(mission, sample(5, first_site));

    auto low_battery = sample(6, first_site);
    low_battery.battery_fraction = 0.2;
    low_battery.home_route_available = false;
    tick(mission, low_battery, Events{{}, 0, false});

    auto home_route_restored = sample(8, first_site);
    home_route_restored.battery_fraction = 0.2;
    tick(mission, home_route_restored);

    auto failure = sample(9, {6, 4, 10});
    failure.fault = Fault::critical;
    tick(mission, failure);
    return mission.state() == State::failed;
}

}  // namespace

int main() {
    const bool nominal_finished = nominal();
    return contingency() && nominal_finished ? 0 : 1;
}
