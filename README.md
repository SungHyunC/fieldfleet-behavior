# FieldFleet Behavior

FieldFleet Behavior is a C++17 state machine for one vehicle in a simulated land survey. It turns telemetry and explicit mission events into a command, an event disposition, and a reason for each transition. The example completes two surveys in one sortie and lands at home. A separate run shows how the same state machine resumes after a route loss, commits to returning on low battery, and stops on a critical fault.

Watch the recorded mission states change through takeoff, survey, return, and landing, with drone 1 stopping at a critical fault.

![Animated 3D replay of the seed-42 FieldFleet survey: drone 1 fails at 10 seconds, drone 0 takes over three tasks, and both survivors land at 33 seconds with nine of nine cells surveyed.](https://raw.githubusercontent.com/SungHyunC/fieldfleet-scenarios/a0c29b0e31e735e0719d9279e11bb2d7b78dfc53/docs/media/fieldfleet-seed42-replay.webp)

**[Watch the full 1080p replay (MP4)](https://raw.githubusercontent.com/SungHyunC/fieldfleet-scenarios/a0c29b0e31e735e0719d9279e11bb2d7b78dfc53/docs/media/fieldfleet-seed42-replay.mp4)**

```mermaid
flowchart LR
    Idle -->|accept first assignment| Takeoff
    Takeoff -->|airborne at climb altitude| Outbound
    Outbound -->|within target tolerances| Survey
    Survey -->|matching completion event| Hold
    Hold -->|accept next assignment| Outbound
    Hold -->|assignment wait expires| Return[Return home]
    Return -->|within approach tolerances| Landing
    Landing -->|ground contact at home| Landed
```

## Quick start

Use CMake 3.16 or later, a C++17 compiler, and a build tool supported by CMake. The example builds and runs without network access once the repository is checked out. These commands use a single-config generator.

```sh
git clone https://github.com/SungHyunC/fieldfleet-behavior.git
cd fieldfleet-behavior
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
(cd build && ctest -C Release --output-on-failure)
./build/fieldfleet_behavior_example
```

CTest reports `100% tests passed, 0 tests failed out of 10`. With a multi-config generator such as Visual Studio, build with `cmake --build build --config Release --parallel` and run `./build/Release/fieldfleet_behavior_example.exe`.

### Example output

The nominal trace reports both survey completions, followed by the assignment wait and the position-confirmed approach and touchdown.

```text
Nominal survey (drone 0)
t=0s idle -> takeoff (assignment_accepted) | climb task=0 target=(0,0,10)
t=1s takeoff -> outbound (takeoff_altitude_reached) | navigate_to_survey task=0 target=(12,8,10)
t=2s outbound -> survey (survey_target_reached) | survey task=0 target=(12,8,10)
t=3s survey -> hold (survey_completed) | hold_position target=(12,8,10)
t=4s hold -> outbound (assignment_accepted) | navigate_to_survey task=1 target=(16,8,10)
t=5s outbound -> survey (survey_target_reached) | survey task=1 target=(16,8,10)
t=6s survey -> hold (survey_completed) | hold_position target=(16,8,10)
t=16s hold -> return_home (assignment_wait_expired) | navigate_home target=(0,0,10)
t=17s return_home -> landing (home_approach_reached) | land target=(0,0,0)
t=18s landing -> landed (touchdown_confirmed) | standby
```

In the contingency trace below, the tick at 6 seconds also carries a survey completion. The battery threshold takes priority and the missing home route delays return. Once the route returns, a critical fault ends the simulated sortie.

```text
t=2s outbound -> hold (mission_route_lost) | hold_position task=0 target=(4,3,10)
t=4s hold -> outbound (conditions_restored) | navigate_to_survey task=0 target=(12,8,10)
t=5s outbound -> survey (survey_target_reached) | survey task=0 target=(12,8,10)
t=6s survey -> hold (low_battery) | hold_position target=(12,8,10)
t=8s hold -> return_home (conditions_restored) | navigate_home target=(0,0,10)
t=9s return_home -> failed (critical_fault) | stop
```

## Embed the library

Check out the repository at `vendor/fieldfleet-behavior` in the parent project and link the provided alias. Tests and examples default to on in a standalone build and off as a subproject. The options are `FIELDFLEET_BEHAVIOR_BUILD_TESTS` and `FIELDFLEET_BEHAVIOR_BUILD_EXAMPLES`. A parent that opts into the tests should also call `enable_testing()` at its top level.

```cmake
add_subdirectory(vendor/fieldfleet-behavior)
add_executable(scenario scenario.cpp)
target_link_libraries(scenario PRIVATE fieldfleet::behavior)
```

This minimal `scenario.cpp` arms a mission at time zero and asks for the first climb command. The complete runnable driver is in [examples/mission.cpp](examples/mission.cpp).

```cpp
#include <fieldfleet/behavior.hpp>

int main() {
    namespace behavior = fieldfleet::behavior;
    behavior::Config config;
    config.drone_id = 0;
    config.home = {0.0, 0.0, 0.0};
    behavior::Mission drone{config};

    behavior::Telemetry telemetry;
    telemetry.position = config.home;
    behavior::Events events;
    events.assignment = behavior::Assignment{0, {12.0, 8.0, 10.0}};

    const auto update = drone.step(telemetry, events);
    return update.command.action == behavior::Action::climb ? 0 : 1;
}
```

Keep one `Mission` per vehicle and sortie. At each simulation tick, pass its telemetry plus any events to `step()`. Read `Update::command` to drive the vehicle model, each event status to decide whether an event needs retrying, and `Update::transition` to record a reason when state or hold intent changes. `command()` gives the current command between updates. After a survey, offer another assignment on a later tick. Report `completed_survey` with the active task ID when coverage is complete. See the [integrated FieldFleet scenarios](https://github.com/SungHyunC/fieldfleet-scenarios).

### Units and input validation

- Give positions in local Cartesian metres, with east as `x_m`, north as `y_m`, and up as `z_m`. Convert a grid cell through its origin and resolution before passing the position. The grid origin and home position may differ.
- Use simulation seconds with strictly increasing timestamps for each vehicle. Divide milliseconds by 1,000. Batch simultaneous events in one `Events` value. Use yaw in radians counterclockwise from east. Multiply east-referenced degrees by `π / 180`, or apply `(90 - heading_degrees) * π / 180` to a clockwise bearing from north. Yaw is validated for finiteness and does not gate arrival.
- Use nonnegative integer vehicle and task IDs with zero as the first ID. A vehicle consumes a task ID once per sortie. IDs may arrive out of numerical order, and different vehicles may use the same task ID. Use battery fractions from 0 to 1, obtained by dividing percentage values by 100.
- Malformed configuration or samples throw `std::invalid_argument`. Sample validation covers time, finite pose, battery range, fault values, and event IDs and targets. An assignment target must be above the home elevation. A rejected sample leaves the state and previous timestamp intact. Valid events that cannot apply return a status such as `not_applicable`, `blocked`, `already_used`, `task_mismatch`, or `preempted`.

## Transition policy

Each sample takes at most one transition. For example, telemetry at the survey target and a completion event on the same outbound tick will enter `survey` and report the completion as `not_applicable`. The caller can submit completion on a later tick. Critical faults take precedence over unexpected ground-contact changes. During an active survey mission, low battery at or below the threshold takes precedence over an explicit return request. Either return trigger wins over waiting deadlines, recovery and survey events. Recoverable fault, missing home route, and missing mission route block active survey work in that order. Expiry wins over assignment or recovery on the exact deadline. An accepted return persists even if the battery subsequently rises.

```mermaid
flowchart TD
    Takeoff & Outbound & Survey -->|recoverable fault or route loss| Hold
    Hold -->|conditions restored before deadline| Takeoff & Outbound & Survey
    Takeoff & Outbound & Survey & Hold -->|return trigger with home route| Return[Return home]
    Takeoff & Outbound & Survey -->|airborne return trigger without home route| Hold
    Hold -->|commit to return with no route| Hold
    Return -->|home route lost| Hold
    Hold -->|home route restored or mission hold expires with home route| Return
    Takeoff & Hold -->|return or mission hold expiry on ground| Landed
    Hold -->|home route needed and contingency deadline reached| Failed
    Landing -->|touchdown away from home| Failed
```

A critical fault can take any nonterminal state to `failed`. Unexpected liftoff from idle or a ground hold, and unexpected touchdown during airborne takeoff, outbound, survey, an airborne hold, or return also lead to `failed`. The normal and contingency holds use separate configurable durations. If a mission contingency expires, the machine returns if it has a home route, reports `landed` if still grounded, and otherwise enters `failed`. If a return-route contingency expires, it enters `failed`, including when the route is restored on the exact expiry tick. An explicit return or low battery while already holding can change the intent and start the return-route deadline while keeping the same position anchor.

## Verification and limitations

The [CI workflow](.github/workflows/ci.yml) builds Release, runs 10 CTest cases, runs the trace example, and builds a separate CMake consumer with both optional targets disabled by default. The tests exercise geometry and exact deadlines, malformed inputs and invalid event sequences, repeated and simultaneous events, interrupted missions, route and fault recovery, terminal states, and interleaved vehicles. Checks run in Release builds with `NDEBUG` enabled.

Arrival uses horizontal radial and vertical absolute tolerances. Takeoff requires the airborne flag and at least the climb altitude less the vertical tolerance. Landing uses a home approach point at the climb altitude, then requires ground contact inside the home tolerances. This policy needs position and ground-contact telemetry even when a deadline has passed. The assignment timer measures time spent waiting after survey completion. The contingency timer measures the time since the first observed interruption or change to return intent. Route flags are supplied by the caller, and a recoverable fault still permits home transit and landing.

The module models one sortie on a synthetic grid. Routing, vehicle motion, battery dynamics, coverage detection, collision avoidance, and coordination belong to the caller. There are no travel-progress deadlines during takeoff, outbound, return, or landing. An airborne hold commands the first observed hold position, so any position error is handled by the vehicle model. The module stores the accepted task IDs for the sortie and has no task queue or persistence. Both `landed` and `failed` are absorbing. Start the next sortie with a fresh `Mission` instance.
