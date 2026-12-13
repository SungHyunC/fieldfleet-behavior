#include <fieldfleet/behavior.hpp>

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>

namespace {

using namespace fieldfleet::behavior;

#define CHECK(condition)                                                                                 \
    do {                                                                                                 \
        if (!(condition)) {                                                                              \
            throw std::runtime_error("line " + std::to_string(__LINE__) + ": " #condition);               \
        }                                                                                                \
    } while (false)

constexpr Position home{0, 0, 0};
constexpr Position approach{0, 0, 10};
constexpr Position site{6, 8, 10};
constexpr Position next_site{8, 6, 11};

Telemetry sample(double time_s, Position position, bool on_ground = false) {
    Telemetry telemetry;
    telemetry.time_s = time_s;
    telemetry.position = position;
    telemetry.on_ground = on_ground;
    return telemetry;
}

Events assign(TaskId id = 0, Position target = site) { return {Assignment{id, target}, {}, false}; }

Events done(TaskId id = 0) { return {{}, id, false}; }

Events return_home() { return {{}, {}, true}; }

void moved(const Update& update, State from, State to, Reason reason, Action action) {
    CHECK(update.transition);
    CHECK(update.transition->from == from);
    CHECK(update.transition->to == to);
    CHECK(update.transition->reason == reason);
    CHECK(update.state == to);
    CHECK(update.command.action == action);
}

void stayed(const Update& update, State state, Action action) {
    CHECK(!update.transition);
    CHECK(update.state == state);
    CHECK(update.command.action == action);
}

void target(const Update& update, Position position) {
    CHECK(update.command.target);
    CHECK(update.command.target->x_m == position.x_m);
    CHECK(update.command.target->y_m == position.y_m);
    CHECK(update.command.target->z_m == position.z_m);
}

template <typename Operation>
void invalid(Operation operation) {
    try {
        operation();
    } catch (const std::invalid_argument&) {
        return;
    }
    throw std::runtime_error("expected std::invalid_argument");
}

void depart(Mission& mission) {
    moved(mission.step(sample(0, home, true), assign()), State::idle, State::takeoff,
          Reason::assignment_accepted, Action::climb);
    moved(mission.step(sample(1, approach)), State::takeoff, State::outbound,
          Reason::takeoff_altitude_reached, Action::navigate_to_survey);
}

void survey(Mission& mission) {
    depart(mission);
    moved(mission.step(sample(2, site)), State::outbound, State::survey, Reason::survey_target_reached, Action::survey);
}

void nominal() {
    Mission mission{Config{}};
    CHECK(mission.state() == State::idle);
    CHECK(mission.command().action == Action::standby);
    const auto takeoff = mission.step(sample(0, home, true), assign());
    moved(takeoff, State::idle, State::takeoff, Reason::assignment_accepted, Action::climb);
    CHECK(takeoff.assignment == EventStatus::accepted);
    CHECK(takeoff.command.task_id == 0);
    target(takeoff, approach);
    const auto outbound = mission.step(sample(1, approach));
    moved(outbound, State::takeoff, State::outbound, Reason::takeoff_altitude_reached, Action::navigate_to_survey);
    target(outbound, site);
    moved(mission.step(sample(2, site)), State::outbound, State::survey, Reason::survey_target_reached, Action::survey);
    const auto holding = mission.step(sample(3, site), done());
    moved(holding, State::survey, State::hold, Reason::survey_completed, Action::hold_position);
    CHECK(holding.completed_survey == EventStatus::accepted);
    CHECK(!holding.command.task_id);
    target(holding, site);
    const auto assigned = mission.step(sample(4, site), assign(1, next_site));
    moved(assigned, State::hold, State::outbound, Reason::assignment_accepted, Action::navigate_to_survey);
    CHECK(assigned.command.task_id == 1);
    target(assigned, next_site);
    moved(mission.step(sample(5, next_site)), State::outbound, State::survey,
          Reason::survey_target_reached, Action::survey);
    moved(mission.step(sample(6, next_site), done(1)), State::survey, State::hold,
          Reason::survey_completed, Action::hold_position);
    const auto returning = mission.step(sample(16, next_site));
    moved(returning, State::hold, State::return_home, Reason::assignment_wait_expired, Action::navigate_home);
    target(returning, approach);
    const auto landing = mission.step(sample(17, approach));
    moved(landing, State::return_home, State::landing, Reason::home_approach_reached, Action::land);
    target(landing, home);
    stayed(mission.step(sample(100, home)), State::landing, Action::land);
    moved(mission.step(sample(101, home, true)), State::landing, State::landed,
          Reason::touchdown_confirmed, Action::standby);
}

void validation() {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    Config config;
    config.drone_id = -1;
    invalid([&] { Mission mission{config}; });
    config = {};
    config.home.z_m = std::numeric_limits<double>::max();
    invalid([&] { Mission mission{config}; });
    config = {};
    config.takeoff_height_m = config.vertical_tolerance_m;
    invalid([&] { Mission mission{config}; });
    config = {};
    config.contingency_wait_s = 0;
    invalid([&] { Mission mission{config}; });
    config = {};
    config.low_battery_fraction = nan;
    invalid([&] { Mission mission{config}; });

    Mission mission{Config{}};
    invalid([&] { mission.step(sample(-1, home, true)); });
    invalid([&] { mission.step(sample(inf, home, true)); });
    stayed(mission.step(sample(0, home, true)), State::idle, Action::standby);
    invalid([&] { mission.step(sample(0, home, true), assign()); });
    invalid([&] { mission.step(sample(1, {nan, 0, 0}, true)); });
    auto malformed = sample(1, home, true);
    malformed.yaw_rad = inf;
    invalid([&] { mission.step(malformed); });
    malformed.yaw_rad = 0;
    malformed.battery_fraction = 1.01;
    invalid([&] { mission.step(malformed); });
    malformed.battery_fraction = 1;
    malformed.fault = static_cast<Fault>(-1);
    invalid([&] { mission.step(malformed); });
    invalid([&] { mission.step(sample(1, home, true), assign(-1)); });
    invalid([&] { mission.step(sample(1, home, true), assign(0, home)); });
    invalid([&] { mission.step(sample(1, home, true), assign(0, {0, inf, 10})); });
    auto critical = sample(1, home, true);
    critical.fault = Fault::critical;
    invalid([&] { mission.step(critical, done(-1)); });
    CHECK(mission.state() == State::idle);
    moved(mission.step(sample(1, home, true), assign()), State::idle, State::takeoff,
          Reason::assignment_accepted, Action::climb);
    invalid([&] { mission.step(sample(0.5, approach)); });
    const auto launched = mission.step(sample(2, approach));
    CHECK(launched.command.task_id == 0);
    CHECK(launched.state == State::outbound);
}

void events() {
    Mission mission{Config{}};
    auto empty = mission.step(sample(0, home, true), done());
    stayed(empty, State::idle, Action::standby);
    CHECK(empty.completed_survey == EventStatus::not_applicable);
    auto low = sample(1, home, true);
    low.battery_fraction = 0.2;
    const auto blocked = mission.step(low, assign());
    stayed(blocked, State::idle, Action::standby);
    CHECK(blocked.assignment == EventStatus::blocked);
    CHECK(mission.step(sample(2, home, true), assign(2)).assignment == EventStatus::accepted);
    const auto duplicate = mission.step(sample(3, home, true), assign(2, next_site));
    stayed(duplicate, State::takeoff, Action::climb);
    CHECK(duplicate.assignment == EventStatus::already_used);
    CHECK(mission.step(sample(4, approach), assign(1)).assignment == EventStatus::not_applicable);
    const auto arrived = mission.step(sample(5, site), done(2));
    moved(arrived, State::outbound, State::survey, Reason::survey_target_reached, Action::survey);
    CHECK(arrived.completed_survey == EventStatus::not_applicable);
    const auto wrong_task = mission.step(sample(6, site), done(1));
    stayed(wrong_task, State::survey, Action::survey);
    CHECK(wrong_task.completed_survey == EventStatus::task_mismatch);
    CHECK(mission.step(sample(7, site), done(2)).completed_survey == EventStatus::accepted);
    const auto repeated = mission.step(sample(8, site), Events{Assignment{2, site}, 2, false});
    stayed(repeated, State::hold, Action::hold_position);
    CHECK(repeated.completed_survey == EventStatus::not_applicable);
    CHECK(repeated.assignment == EventStatus::already_used);
    CHECK(mission.step(sample(9, site), assign(1, next_site)).assignment == EventStatus::accepted);
    CHECK(mission.step(sample(10, next_site)).state == State::survey);
    CHECK(mission.step(sample(11, next_site), done(2)).completed_survey == EventStatus::task_mismatch);
}

void geometry() {
    Mission mission{Config{}};
    mission.step(sample(0, home, true), assign());
    stayed(mission.step(sample(100, approach, true)), State::takeoff, Action::climb);
    stayed(mission.step(sample(200, {0, 0, 9.49})), State::takeoff, Action::climb);
    moved(mission.step(sample(201, {0, 0, 9.5})), State::takeoff, State::outbound,
          Reason::takeoff_altitude_reached, Action::navigate_to_survey);
    stayed(mission.step(sample(1000, {6.4, 8.4, 10})), State::outbound, Action::navigate_to_survey);
    stayed(mission.step(sample(1001, {6, 8, 10.51})), State::outbound, Action::navigate_to_survey);
    moved(mission.step(sample(1002, {6.5, 8, 10.5})), State::outbound, State::survey,
          Reason::survey_target_reached, Action::survey);
    moved(mission.step(sample(1003, site), return_home()), State::survey, State::return_home,
          Reason::return_requested, Action::navigate_home);
    stayed(mission.step(sample(2000, home)), State::return_home, Action::navigate_home);
    moved(mission.step(sample(2001, {0, 0.5, 9.5})), State::return_home, State::landing,
          Reason::home_approach_reached, Action::land);
    moved(mission.step(sample(2002, {0, 0.5, 0.5}, true)), State::landing, State::landed,
          Reason::touchdown_confirmed, Action::standby);
}

void route() {
    Mission mission{Config{}};
    depart(mission);
    const Position anchor{2, 3, 10};
    auto telemetry = sample(2, anchor);
    telemetry.mission_route_available = false;
    const auto interrupted = mission.step(telemetry, assign(1));
    moved(interrupted, State::outbound, State::hold, Reason::mission_route_lost, Action::hold_position);
    CHECK(interrupted.assignment == EventStatus::preempted);
    CHECK(interrupted.command.task_id == 0);
    telemetry.time_s = 3;
    telemetry.position = {2, 4, 10};
    const auto repeating = mission.step(telemetry, assign(1));
    stayed(repeating, State::hold, Action::hold_position);
    CHECK(repeating.assignment == EventStatus::blocked);
    target(repeating, anchor);
    const auto recovered = mission.step(sample(4, site), done());
    moved(recovered, State::hold, State::outbound, Reason::conditions_restored, Action::navigate_to_survey);
    CHECK(recovered.completed_survey == EventStatus::not_applicable);
    CHECK(recovered.command.task_id == 0);
    CHECK(mission.step(sample(5, site)).state == State::survey);
    CHECK(mission.step(sample(6, site), return_home()).request_return == EventStatus::accepted);
    auto missing_home = sample(7, approach);
    missing_home.home_route_available = false;
    moved(mission.step(missing_home), State::return_home, State::hold, Reason::home_route_lost, Action::hold_position);
    auto home_restored = sample(8, approach);
    home_restored.mission_route_available = false;
    home_restored.fault = Fault::recoverable;
    const auto inbound = mission.step(home_restored, return_home());
    moved(inbound, State::hold, State::return_home, Reason::conditions_restored, Action::navigate_home);
    CHECK(inbound.request_return == EventStatus::already_used);
    home_restored.time_s = 9;
    moved(mission.step(home_restored), State::return_home, State::landing, Reason::home_approach_reached, Action::land);
}

void fault() {
    Mission mission{Config{}};
    survey(mission);
    auto faulted = sample(3, site);
    faulted.fault = Fault::recoverable;
    faulted.mission_route_available = false;
    const auto waiting = mission.step(faulted, done());
    moved(waiting, State::survey, State::hold, Reason::recoverable_fault, Action::hold_position);
    CHECK(waiting.command.task_id == 0);
    CHECK(waiting.completed_survey == EventStatus::preempted);
    faulted.time_s = 4;
    faulted.fault = Fault::none;
    stayed(mission.step(faulted), State::hold, Action::hold_position);
    moved(mission.step(sample(5, site)), State::hold, State::survey, Reason::conditions_restored, Action::survey);
    CHECK(mission.step(sample(6, site), done()).completed_survey == EventStatus::accepted);

    Mission grounded{Config{}};
    grounded.step(sample(0, home, true), assign());
    auto paused = sample(1, home, true);
    paused.fault = Fault::recoverable;
    moved(grounded.step(paused), State::takeoff, State::hold, Reason::recoverable_fault, Action::standby);
    moved(grounded.step(sample(2, home, true)), State::hold, State::takeoff, Reason::conditions_restored, Action::climb);
    auto airborne_fault = sample(3, {0, 0, 2});
    airborne_fault.fault = Fault::recoverable;
    moved(grounded.step(airborne_fault), State::takeoff, State::hold, Reason::recoverable_fault, Action::hold_position);
    moved(grounded.step(sample(4, {0, 0, 2})), State::hold, State::takeoff,
          Reason::conditions_restored, Action::climb);
    moved(grounded.step(sample(5, home, true)), State::takeoff, State::failed,
          Reason::unexpected_touchdown, Action::stop);
}

void deadlines() {
    Mission idle_wait{Config{}};
    survey(idle_wait);
    idle_wait.step(sample(3, site), done());
    stayed(idle_wait.step(sample(std::nextafter(13.0, 0.0), site)), State::hold, Action::hold_position);
    const auto exact = idle_wait.step(sample(13, site), assign(1));
    moved(exact, State::hold, State::return_home, Reason::assignment_wait_expired, Action::navigate_home);
    CHECK(exact.assignment == EventStatus::preempted);

    Mission interrupted{Config{}};
    depart(interrupted);
    auto unreachable = sample(2, approach);
    unreachable.mission_route_available = false;
    interrupted.step(unreachable);
    unreachable.time_s = std::nextafter(7.0, 0.0);
    stayed(interrupted.step(unreachable), State::hold, Action::hold_position);
    moved(interrupted.step(sample(7, approach)), State::hold, State::return_home,
          Reason::contingency_wait_expired, Action::navigate_home);

    Mission stranded{Config{}};
    depart(stranded);
    auto no_home = sample(2, site);
    no_home.home_route_available = false;
    const auto diversion = stranded.step(no_home, return_home());
    moved(diversion, State::outbound, State::hold, Reason::return_requested, Action::hold_position);
    CHECK(diversion.request_return == EventStatus::accepted);
    no_home.time_s = 6;
    CHECK(stranded.step(no_home, return_home()).request_return == EventStatus::already_used);
    moved(stranded.step(sample(7, site)), State::hold, State::failed,
          Reason::contingency_wait_expired, Action::stop);

    Mission no_routes{Config{}};
    depart(no_routes);
    no_home.time_s = 2;
    no_routes.step(no_home);
    no_home.time_s = 7;
    moved(no_routes.step(no_home), State::hold, State::failed, Reason::contingency_wait_expired, Action::stop);
}

void priority() {
    Mission mission{Config{}};
    survey(mission);
    auto sample_with_low_battery = sample(3, site);
    sample_with_low_battery.battery_fraction = 0.2;
    sample_with_low_battery.fault = Fault::recoverable;
    sample_with_low_battery.home_route_available = false;
    const Events simultaneous{Assignment{1, next_site}, 0, true};
    const auto low = mission.step(sample_with_low_battery, simultaneous);
    moved(low, State::survey, State::hold, Reason::low_battery, Action::hold_position);
    CHECK(low.assignment == EventStatus::preempted);
    CHECK(low.completed_survey == EventStatus::preempted);
    CHECK(low.request_return == EventStatus::preempted);
    CHECK(!low.command.task_id);
    const auto recovery = mission.step(sample(4, next_site), simultaneous);
    moved(recovery, State::hold, State::return_home, Reason::conditions_restored, Action::navigate_home);
    CHECK(recovery.request_return == EventStatus::already_used);
    CHECK(recovery.assignment == EventStatus::not_applicable);
    sample_with_low_battery.time_s = 5;
    sample_with_low_battery.fault = Fault::critical;
    moved(mission.step(sample_with_low_battery, simultaneous), State::return_home, State::failed,
          Reason::critical_fault, Action::stop);

    Mission changed_intent{Config{}};
    depart(changed_intent);
    auto no_home = sample(2, {2, 3, 10});
    no_home.home_route_available = false;
    moved(changed_intent.step(no_home), State::outbound, State::hold, Reason::home_route_lost, Action::hold_position);
    no_home.time_s = 6;
    no_home.position = {4, 5, 10};
    const auto diverted = changed_intent.step(no_home, return_home());
    moved(diverted, State::hold, State::hold, Reason::return_requested, Action::hold_position);
    CHECK(diverted.request_return == EventStatus::accepted);
    target(diverted, {2, 3, 10});
    moved(changed_intent.step(sample(7, site)), State::hold, State::return_home,
          Reason::conditions_restored, Action::navigate_home);
}

void terminal() {
    Mission failed{Config{}};
    depart(failed);
    auto emergency = sample(2, site, true);
    emergency.fault = Fault::critical;
    const auto stopped = failed.step(emergency, return_home());
    moved(stopped, State::outbound, State::failed, Reason::critical_fault, Action::stop);
    CHECK(!stopped.command.target);
    CHECK(stopped.request_return == EventStatus::preempted);
    const auto ignored_assignment = failed.step(sample(3, home, true), assign(3));
    stayed(ignored_assignment, State::failed, Action::stop);
    CHECK(ignored_assignment.assignment == EventStatus::not_applicable);

    Mission cancelled{Config{}};
    cancelled.step(sample(0, home, true), assign());
    moved(cancelled.step(sample(1, home, true), return_home()), State::takeoff, State::landed,
          Reason::return_requested, Action::standby);
    emergency.time_s = 2;
    stayed(cancelled.step(emergency, assign(1)), State::landed, Action::standby);

    Mission off_target{Config{}};
    depart(off_target);
    off_target.step(sample(2, site), return_home());
    off_target.step(sample(3, approach));
    moved(off_target.step(sample(4, {1, 0, 0}, true)), State::landing, State::failed,
          Reason::touchdown_away_from_home, Action::stop);

    Mission unsolicited_takeoff{Config{}};
    moved(unsolicited_takeoff.step(sample(0, approach), assign()), State::idle, State::failed,
          Reason::unexpected_liftoff, Action::stop);
}

void independence() {
    Config second;
    second.drone_id = 1;
    second.home = {20, 30, 5};
    Mission alpha{Config{}};
    Mission bravo{second};
    CHECK(alpha.drone_id() == 0);
    CHECK(bravo.drone_id() == 1);
    depart(alpha);
    const auto launch = bravo.step(sample(0, second.home, true), assign(0, {26, 38, 15}));
    moved(launch, State::idle, State::takeoff, Reason::assignment_accepted, Action::climb);
    target(launch, {20, 30, 15});
    auto nearby_fault = sample(2, approach);
    nearby_fault.fault = Fault::critical;
    alpha.step(nearby_fault);
    const auto successful_departure = bravo.step(sample(1, {20, 30, 15}));
    moved(successful_departure, State::takeoff, State::outbound, Reason::takeoff_altitude_reached,
          Action::navigate_to_survey);
    CHECK(successful_departure.command.task_id == 0);
    CHECK(alpha.state() == State::failed);
}

struct Case {
    std::string_view name;
    void (*run)();
};

constexpr Case cases[] = {{"nominal", nominal}, {"validation", validation}, {"events", events},
                          {"geometry", geometry}, {"route", route}, {"fault", fault}, {"deadlines", deadlines},
                          {"priority", priority}, {"terminal", terminal}, {"independence", independence}};

}  // namespace

int main(int argc, char** argv) {
    if (argc == 2) {
        for (const auto& test : cases) {
            if (test.name == argv[1]) {
                try {
                    test.run();
                    return 0;
                } catch (const std::exception& error) {
                    std::cerr << test.name << ": " << error.what() << '\n';
                    return 1;
                }
            }
        }
    }
    std::cerr << "provide a registered CTest case name\n";
    return 2;
}
