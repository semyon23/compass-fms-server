<p align="center">
  <img src="docs/banner.svg" alt="COMPASS Fleet Manager Server — Fleet control" width="100%">
</p>

# Fleet control · `fleet_control`

Assigns missions to available robots and reserves the nodes and lanes they need. A robot waits when another robot holds the next section of its route. Operators use this service to create or cancel missions and see how far each robot is allowed to travel.

## Mission assignment diagnostics

POST `/api/fms/missions` accepts an optional `source` (`UI`, `MES` or `UNKNOWN`), a string
`externalOrderId` and an RFC 3339 `dueAt`. Keep leading zeroes in the external ID. Control sets
`SYSTEM` for service missions. The source is client metadata and grants no permissions.
`createdAt` stays fixed. A return to the queue starts a new `queuedAt` and clears the current
`assignmentAttemptId`. Each confirmed assignment has a new attempt ID.

Use GET `/api/fms/missions/{id}/assignment` for the latest saved selection. Check `missionRevision`
against the mission card. A null candidate list means no report is available. One robot can have
multiple arrival nodes. Only `WITH_TRAFFIC` rows contain a travel estimate (`arrivalMs` in milliseconds)
and empty travel distance (`emptyDistanceM`). A lower bound is provisional. A read never schedules work.
A group decision can select a slower approach for one mission to improve the whole allocation.

Use GET `/api/fms/events?missionId={id}` for assignment, wait and order events. Deduplicate pages by
numeric event ID. The older mission history endpoint keeps STATE, STEP and ACTION events.
An order with an unknown outcome requires reconciliation. Never resend it from the UI.
Connect traffic waits by `waitId` and routes by `assignmentAttemptId`. Check the registration and map instance.

## Operator commands

Get `/api/fms/robots/{id}/recovery-assessment` before opening a confirmation dialog. Check the action's
`allowed` and `reasonCode`. Pass `expectedRegistrationId` and `expectedAssessmentId` from that response
in the POST query or body. Control checks the current state again before handing the command to Dispatch.
A change of connection invalidates the previous assessment. The separate route assessment applies to
a running mission with a confirmed route. A queued mission cannot receive a grant from that endpoint.

Use POST `/api/fms/robots/{id}/pause`, `/resume` or `/position`. Send a new `Idempotency-Key` for each
operator decision (1–64 letters, digits, hyphens or underscores). The query or JSON field `requestId`
accepts the same key. Position requires `mapId` and `nodeId`. Include `expectedMapInstanceId` and
`expectedMapVersion` from the assessment. Supply `theta` in radians when needed.
Without a key each POST creates an independent request for compatibility with older clients.

- Keep the key until the result is known. After a lost response use GET `/api/fms/commands?requestId={key}`
  or GET `/api/fms/commands/{commandId}`. Never retry automatically. A repeated POST with the same registration,
  action and parameters reads the existing record. A conflicting request returns 409.
- HTTP 202 acknowledges the request. Only an unambiguous instant action result with the matching action ID
  can set `SUCCEEDED` or `FAILED`. `REJECTED` means the request was declined before handoff.
  `UNKNOWN` can still receive a late result. A changed pose or pause flag alone cannot complete a command.
- Apply database migration 017 and update Dispatch before enabling the new Control. The existing journal
  event types `PAUSED`, `RESUMED` and `POSITION` record handoff. The `COMMAND_*` events track execution.

## Mission lifecycle

[MissionCatalog](missions/MissionCatalog.hpp) owns the active queue and unconfirmed writes. The [lifecycle rules](missions/MissionLifecycle.hpp) apply priorities, requested robot IDs and cancellation. The `fleet_control_missions` target has no routing, RPC or database dependency.

- Reuse the same client ID for a retry. Control compares the submitted fields before checking the current map and robot registry. An identical request returns the latest document with HTTP 200. Changed content returns 409. A new request returns 201 after storage confirms creation.
- [Mission stops](maps/MissionStops.cpp) checks permitted destinations and directed connectivity through successive station approaches. A successful check grants no movement rights.
- An operator must finish or cancel a Control assignment before deleting or repositioning the robot. A pending operator request blocks concurrent assignment to that robot.
- A queued cancellation is final locally. After dispatch, Control keeps the binding and traffic protection while the cancellation is pending. The Dispatch checkpoint supplies the outcome. A step's optional `attempts` field counts executions of that step. The AddMission journal tracks its own command attempt separately.
- A malformed active record prevents the mission store from becoming ready. Check the Control log and the database record together. Control retries the full load. An unconfirmed final remains visible to Control until storage confirms it. Direct database readers can still see the previous version during this interval.

## Planning boundary

The [planning coordinator](planning/include/planning/PlanningCoordinator.hpp) links Control to the public APIs of both planning libraries. Its inputs are immutable snapshots. [PlanningControl](control/PlanningControl.cpp) subscribes to mission updates and connects the registry to [one owner per map](control/MapSession.cpp). The owner uses the mission planner for assignments and the traffic planner for routes and base decisions. Only the [command channel](fleet/CommandChannel.cpp) can hand motion and cancellation requests to Dispatch.

- `prepare_candidates` checks that the mission and traffic snapshots share a map, map version and sequence. The result retains the traffic environment revision for later route estimates.
- `assess_traffic` asks the traffic planner for a schedule without requesting permission to move. Existing reservations remain protected. The caller owns the planning state.
- `plan_decisions` requests a schedule and, when the map has a base policy, a proposed boundary for each eligible robot.

The [map adapter](planning/include/planning/environment/MapAdapter.hpp) builds a separate traffic environment for each map version and revision. Pass `prepare_map` the record identity, the parsed database body (the `map` object in an editor export) and any available geometry profiles. It returns a complete environment or a list of issues with object identifiers and fields. Control retains the source document for action parameters and other execution details.

- Image coordinates use the resolution, image height and full origin, including yaw. Headings and trajectory control points are already in world coordinates. Verify maps with nonzero origin yaw against the editor before switching live traffic.
- Directed edges retain their own limits. An omitted `maxSpeed` defaults to 1 m/s in the editor schema. Zero closes that direction. The core groups matching physical passages, checks station approaches and applies speed and blocked zones.
- Sampled turns use transit waypoints. Explicit trajectories support linear segments. Higher-degree curves, manual section rules, corridors requiring release and other zone types return an error.

The [robot adapter](planning/include/planning/robot/RobotAdapter.hpp) separates stable passport data from the load observation in each State. [Fetch the passport](fleet/FetchProfile.cpp) when Dispatch announces a new `factsheet_received_at`. Match its manufacturer and serial number against the registry. Include `profile.geometry` in the map environment and change the environment revision when the profile changes. [Convert the status](fleet/PlanningInputs.cpp) using the matching robot ID and passport timestamp. Readiness, confirmed start, freshness and active operations belong to the snapshot builder.

- COMPASS uses the `mechanical` envelope for the unloaded body. Check its extent against the declared dimensions. Other envelope names require an agreed meaning before use. The adapter preserves the robot reference point.
- Dispatch retains the load position, weight, dimensions and box reference. The `loads_observed` flag distinguishes an observed empty list from missing data. Upgrade Dispatch, Database and Control together using the updated protobuf definitions.
- Measured load dimensions and positions take precedence. For incomplete observations, protect all matching passport configurations and use their lowest speed limit. If the angle is unknown, the protected square covers every rotation about the reported center.
- With no load observation, an exhaustive set of known configurations can protect the robot during traffic planning. Assignment remains unavailable. An unbounded load returns an error. Keep existing reservations and block dependent grants until the uncertainty is resolved.

### Live map and fleet inputs

[PlanningMaps](maps/PlanningMaps.cpp) keeps the editor document for each Database version.
[PlanningFleet](fleet/PlanningFleet.cpp) matches each registration with a live Dispatch State and its passport.
These adapters run on the Control event loop. They populate the map contexts without starting a second command sender.

- A changed map or passport invalidates outstanding calculations. Once a calculation has started, the map owner must check the replacement against the protected route before it can activate the new environment.
- A missing robot location blocks all maps until Control can identify the affected map. Unknown cargo dimensions on a known map block that map when neither State nor the passport can bound the load.
- A lost map write reply suspends the map until Database confirms the stored version or deletion. A position request holds its map through both RPCs. The editor checks directed connectivity, including the return path from a station. Position requests and the active route graph use the same [image transformation](planning/environment/MapCoordinates.hpp) as the planner, including the yaw of the map origin.
- Removing a robot from the registry cannot release its last known position. A replacement registration with the same ID and a change of map both require reconciliation if the former robot still occupies the map.

### Planning snapshots

1. [Read the live status](fleet/PlanningObservations.cpp) with the Dispatch instance from the stream and the matching robot profile. The State carries the passport timestamp at reception. A later passport change requires a new State. A stored status cannot confirm progress.
2. Keep one [observation history](planning/include/planning/snapshots/ObservationHistory.hpp) per robot and verified connection. Sample UTC and the Control monotonic clock together. Account for delivery time once. A repeated or older header leaves the last observation unchanged. A new State with unchanged facts can refresh it without a new calculation. Reconcile a changed session before creating its history and carry the last Control sequence forward.
3. Use `confirm_move` to match a running step and attempt to the issued route. Match the Control revision to Dispatch progress and the VDA update ID to the observed order. The visit index distinguishes repeated nodes. Only the matching State can request a base review.
4. On the map owner's thread, [build both snapshots](planning/include/planning/snapshots/BuildSnapshots.hpp) from the same observation set, map version, queue and clock sample. Provide assignment access and any outstanding load changes. The results own their data. Keep the original observation time and sequence across recalculations so the traffic core can reject expired or repeated requests.

On a missing or contradictory input, preserve existing commitments and defer dependent grants until the data agree. An old observation cannot establish readiness. The snapshot builder neither sends orders nor releases resources.

### Independent maps

The [planning registry](planning/include/planning/MapPlanningContext.hpp) keeps one context per independent map. The owner serializes updates to observations, mission queues, confirmed moves and load changes. Keep shared doors, lifts and transitions under coordinated control. Separate map IDs alone do not establish physical independence.

- Call `begin` on the owner and pass the immutable calculation to a worker. The context assigns its own sequence. A second calculation on the same map waits for completion or acknowledged cancellation. Independent contexts can run concurrently.
- Return the outcome of `assess` to `finish` on the owner. Use `abandon` with the original snapshot ID if a worker fails. A late reply cannot close a newer calculation. This assessment sends no commands. A current snapshot ID alone gives no authority to move.
- Use `stage` for a prepared map version or profile revision. Call `begin_replacement` to rebuild reservations from observations with fresh planner state. [Check compatibility](planning/maps/EnvironmentChange.cpp) against the active route, corridor rules, occupied areas and issued base. The active environment stays in place until the owner accepts the result. A pending command, stale observation or conflict defers activation. Discard a failed candidate by its exact ID or stage a newer one.
- Record both the previous and expected load footprints during a load change. Confirm the operation with its ID and a newer matching observation. If a changed footprint would rewrite an already applied State, wait for a fresh observation. The existing reservations remain in force.

### Assigning work on one map

[PlanningAssignments](assignment/PlanningAssignments.cpp) projects ordinary queued work from the
[mission catalog](missions/MissionCatalog.cpp) when the queue or prepared map changes. The service and isolated scenarios use the same assignment callbacks.
Use `assignment::selection` with the validated mission settings, waiting allowance and completion callback.
The owner accepts the core's proposed group without sorting it again.

- Check all steps, their action keys and the [station and approach requirements](assignment/Requirements.cpp).
  Exclude a dead-end approach if the next stop cannot be reached. A missing Drop source holds that job.
  A confirmed source excludes its robot from that Pick. Assignment alone cannot release cargo or a station.
- A busy robot stays in the traffic snapshot even if its State still reports idle. Recheck the catalog
  revision, mission identities, requested robots and current bindings before committing the group.
  A stale group changes no binding or skip counter. Successful updates enter the existing write queue.
  Database writes are asynchronous and individual. They do not form a transaction across missions.
- The API checks equipment and load requirements before saving the mission. Assignment uses the same parser for actions and the robot passport for capabilities.

1. The owner checks `needs_assignment()` after queue or readiness changes. Call `begin_assignment` with the snapshot settings and an [assignment policy](planning/include/planning/assignment/Assignment.hpp). Supply a positive waiting allowance. Control allows 60 seconds of total waiting in addition to the driving time of each candidate route. The separate 50 ms default limits computation across both planners.
2. On the worker, call [PlanningCoordinator::assign](planning/assignment/Selection.cpp) with the returned task. The mission planner filters candidates and chooses pairs. The [route evaluator](../traffic_planning_core/include/traffic_planning_core/RouteEvaluation.hpp) shares reservations and reverse distances within this calculation. SIPP checks selected approaches against current traffic. Each check preserves the target station and its permitted entrance. A route estimate cannot grant a base.
3. Return the review to the owner. Pass [apply_assignments](planning/assignment/Application.cpp) only the proposed pairs to bind in memory. An empty list accepts none. The owner checks task identity, environment, queue, freshness and readiness before changing any binding. Only applied pairs affect queue history. Keep the returned bindings for joint traffic planning. A new idle observation cannot cancel an assignment. Use `release_assignment` with its original snapshot ID after confirmed completion or cancellation.
4. After a partial result with no accepted pairs, another `begin_assignment` can resume on the same valid snapshot. A change to the queue, robot facts, environment or planning settings invalidates that continuation. If the worker fails, call `abandon_assignment` with the exact task. Its snapshot ID alone cannot distinguish consecutive slices.

### Planning movement for bound missions

1. After applying assignments, start a fresh traffic review. The [movement adapter](planning/movement/Requests.cpp) uses the target and physical approach of the active step. The original robot assignment stays fixed across steps. It checks the environment revision, observations and access. Each search starts at the confirmed position or at the end of the released base. Assignment, later steps, extensions and service trips use the same rule. The journal keeps the field `window_ms` for compatibility and uses it as the waiting allowance for new searches. Issued rights remain unchanged.
2. Keep every robot in the snapshot, including idle obstacles and robots awaiting a command outcome. The traffic planner protects the issued path. SIPP searches from its endpoint or from a confirmed idle position. PBS compares the routes together. It prefers a continuation over a new start when queue protection, mission priority and waiting time are equal. The original station remains a shared resource even when a specific entrance is required.
3. Read [movement_review()](planning/include/planning/MapPlanningContext.hpp) on the map owner after a successful `finish`. It returns an immutable report for the current snapshot. Check `holds` for bindings without requests and `result().proposals` for schedules, limitations and failures. Recheck the source before using a retained report. An input change can invalidate it.
4. A stopped order, a target at the end of the issued path or a robot already at its approach requires confirmation from Control before advancing the mission. A changed environment requires a new target check. The report grants no movement rights and sends no commands.

### Reading movement on the Control thread

- Build the automatic cycle with [movement_cycle](planning/runtime/PlanningRuntime.cpp). The runtime takes the base thresholds from the same validated traffic settings. Each map supplies its clock and snapshot sequence. The assignment budget applies only to assignment.
- The owner checks the catalog binding before planning, when preparing and installing a command, and at handoff. A pause or cancellation prevents new grants. Keep the existing protection until Control confirms the outcome.
- After acceptance, keep the same Dispatch ticket for progress within that order revision. The [owner](planning/maps/CommandFeedback.cpp) checks the visit and the current State in either arrival order. A newer State can update occupancy within the accepted base. A disagreement prevents extension. A repeated report never installs the route again.
- Read [movement_status](planning/movement/Status.cpp) on the owner or call `PlanningRuntime::routes` with an optional map ID. A proposed start has an origin and a planned route. A pending extension or detour leaves the previously accepted boundary and tail visible. Reading this view does not trigger a search.
- The optional `published` callback receives a current review before command selection. [MovementWarnings](alarms/MovementWarnings.cpp) combines waits across maps. A cyclic wait or a confirmed idle blocker can raise an alarm after ten seconds at the same node. Remove a map explicitly when retiring it.
- The route and recovery endpoints read the published map status. They neither start a search nor authorize an order. Recovery assessment requires a current, released route for the assigned robot.

### Reviewing base extensions

1. [PlanningRuntime](planning/runtime/PlanningRuntime.cpp) passes `base_length_m` and `base_extension_threshold_m` from the validated traffic settings to each map. A standalone `PlanningRegistry` without a horizon only requests forecasts. Assignment and map replacement never request new rights.
2. The core checks the remaining distance, a fresh request from the robot and the last opportunity to extend before the boundary. Any one can trigger a review. The Control timer provides no guarantee of another State on an edge. A robot waiting at its confirmed boundary can receive an extension if the other conditions hold. A stopped robot on an edge must wait.
3. Keep the full map in each review. Read `result().base_checks` for the IDs checked again and `result().plans` for all decisions. A fresh observation from the leader can unblock a follower whose own State is still valid. Elapsed time alone cannot release a node.
4. An execution without an eligible mission uses `ExtensionAccess::ProtectOnly`. Its occupied space, issued path and pending commands remain protected. By default Control records `NotIssued` for every proposed command. The owner retains the last confirmed boundary and any open request for that boundary.

### Checking decisions after an update

1. Use [plan_decisions](../traffic_planning_core/include/traffic_planning_core/TrafficPlanner.hpp) to retain the snapshot, result and dependencies together. The map owner increments each robot's revision for changes to its assignment, execution, access, load or significant observations. A repeated observation can confirm freshness.
2. When inputs change during a calculation, `finish` returns `OutdatedResult` and keeps the previous protection. If `needs_validation()` is true, call `begin_validation` on the owner and run `assess` on a worker. For a manually scheduled map use `Target::Validation`. The automatic schedule queues this check once and requests a fresh review even if validation fails.
3. [validate_decision](../traffic_planning_core/src/planning/DecisionValidation.cpp) compares the original participants with the current snapshot and checks new occupancy and commitments across the map. A changed dependency defers the connected proposals. Missing bounds prevent proof of independence. Validation does not run SIPP or PBS.
4. Read `validated_movements()` on the owner after a successful check or use the optional `AutomaticPlanning::validated` callback. The report identifies both snapshots. Retained schedules refer to their original times. A new input or calculation clears the owner's report. An update during validation discards the reply. The fresh pass is still required to update planning state.
5. The runtime uses the same base policy for planning and validation. The core verifies the combined rights again and returns only matching original grants. Validation alone never installs a reservation or sends a command.

### Preparing Dispatch commands

1. Enable `dispatch::Mode::Prepare` on a map calculation or supply `CommandSelection` to `Assess` or `AutomaticPlanning`. The worker validates the proposed rights. The [owner](planning/maps/Dispatch.cpp) publishes immutable offers only for matching bindings. After an input change the core returns current occupancy with the independent grants. Control never installs the old snapshot.
2. Run [prepare_start](fleet/DispatchMission.cpp) on a worker with the assigned mission, passport and load observation from the same snapshot. The [itinerary](planning/assignment/Itinerary.cpp) checks future approaches and load changes. Only the first route uses a live grant. Each later route releases its origin only. The owner checks the prepared offer again before installation.
3. For an update, supply a verified `GetMissionResponse` and the expected AddMission attempt. Check the Dispatch instance, step attempt, confirmed revision, observation, route and released count. An extension increases the absolute count including the origin. If a new edge limit differs from the transmitted horizon, defer the extension. A reroute requires a confirmed stop at the released boundary. [Tail validation](../proto/move_tail.cpp) preserves the stitch node, destination and eligible load actions.
4. Return only prepared robot and command IDs from the selector. The owner calls `install_commands` once for the selection. The core applies all selected reservations together as `Installed`. Other proposals remain `NotIssued`. The next review retains the pending path without assuming progress. An invalid selection leaves the prior state unchanged.
5. Build the [journal record](fleet/CommandJournal.cpp) with `PreparedRequest::journal(ticket)`. The [transport adapter](services/PlanningRpc.cpp) persists the record in Database before sending the request. Keep the ticket, exact request and acknowledgement. Before transport, call `PreparedRequest::take` on the owner with the stored record. An absent, changed or resolved record cannot authorize handoff. The owner checks identity, freshness, protection and the Add attempt again. Each ticket permits one handoff.
6. Rebuild Control and Dispatch together with [the shared schema](../proto/fms_types.proto). The route carries speed limits, intermediate polyline points, corridor dimensions, orientation, equipment constraints and position tolerances. An older Dispatch can ignore these additional fields.

### Changing the active step

1. Dispatch starts the next step or a permitted retry. Keep the original Add attempt. Match the new order to a fresh State, the mission status and the open journal with [synchronize_step](fleet/ExecutionRecovery.cpp). Each earlier step must have reached its destination and finished its actions.
2. Check the [load observation](planning/assignment/Cargo.cpp) after each transfer. Keep the possible pick footprint protected until the new State confirms the cargo. A robot with a missing or ambiguous observation cannot receive an extension.
3. The [map owner](planning/maps/StepProgress.cpp) switches protection before requesting an extension. For a live retry, require the next attempt at the original start with the same released prefix. Dispatch retains the route revision and resets the VDA update ID. Use recovery if a transition was missed.
4. Continue with ExtendMission for the active step. Finish the mission only after the final action and a matching stopped State. The [isolated scenarios](unit_tests/test_mission_steps.cpp) cover transitions, retries and recovery.

### Resolving a Dispatch command

Keep the prepared request and its exact ticket on the map owner. Deliver transport events through `runtime::Update`. The [Dispatch adapter](fleet/DispatchReplies.cpp) translates protobuf messages. The [map owner](planning/maps/CommandFeedback.cpp) checks them against robot observations. The [traffic core](../traffic_planning_core/src/state/CommandFeedback.cpp) updates the rights for one command in the current planning state.

1. Before handoff, use `report_command(ticket, Delivery::CancelledBeforeSend, now)` only if the request will never be sent. A failed freshness check alone leaves the reservation in place. Once `take` succeeds, this cancellation is forbidden.
2. On a successful RPC, call `PreparedRequest::acknowledge`. The robot still needs to confirm the order. Submit mission stream updates to `observe` with the instance ID of that stream. The adapter retains one early status until the RPC reply identifies the mission and step start times. Forward each live State to the normal map observation path. Either source may arrive first.
3. On transport failure or timeout, report `Delivery::Unknown`. Keep the entire possible route protected. Use `observation_request()` and `reconcile` for a scoped read. Verify the Dispatch instance, Add attempt, step, effective route including the horizon, released count and revision. A failed read or an unpublished revision does not release space.
4. The robot State must be fresh, newer than the handoff observation and consistent with the order, update, node visit and route. An update rejection needs the old order update. A failed start needs an explicit order rejection and evidence that the robot remains parked at the origin. A completed movement needs the final order and a confirmed stop at its destination. The next planning cycle then verifies the stationary footprint.
5. Settle each member of a group independently. A repeated final receipt has no effect. A rejected command blocks another automatic attempt for that binding until reconciliation or release. A separate [passage receipt](planning/dispatch/Passages.cpp) records a queue pass only after the core accepts motion through the relevant visit.

### Recovering a map

1. On a connection loss, post [interrupt](planning/recovery/Recovery.cpp) to the owner immediately. Keep its ticket for that robot and loss. A newer loss supersedes the ticket and any pending review. The traffic planner preserves occupied space, committed and possible routes, outstanding exits and command IDs. Other robots can use independent lanes.
2. On startup or a new Dispatch instance, call `restart` before normal events with the complete roster on this map. Include robots identified only by open journal records. The owner also includes any previously known robots. An unknown route blocks new grants on that map until its bounds are verified. Resolve the map of any unlocated robot before admitting affected traffic.
3. Dispatch checks the new probe. Use `read_live_state` for the resulting observation. Supply a complete open command list for the robot, a ready inventory from the expected Dispatch instance and the original mission requirements to the [recovery adapter](fleet/ExecutionRecovery.cpp). A failed list request cannot stand for an empty list. Use `recover_parked` only for an idle robot with no open commands or assigned Dispatch mission.
4. Use `checkpoint_request` to obtain the immutable Add receipt and the effective route. For active execution, use a scoped live mission read with the expected instance, robot and Add attempt. The [journal](fleet/CommandJournal.cpp) records `planning/2` metadata for each step and attempt. Check contiguous revisions within each step for the same Add attempt and environment revision. A `planning/1` record identifies only the first attempt of s0. Inconsistent evidence keeps the protection in place.
5. The adapter compares the checkpoint grant with the transmitted VDA update and checks the robot against the accepted update. An unresolved extension protects its entire possible path. An explicit rejection preserves the preceding boundary. Neither condition permits another automatic extension. Use `Cause::Recheck` with a newer observation to resolve a held update. A pending command still present in memory retains its original protection until a definitive outcome arrives.
6. Call `stage_recovery` on the owner with the original ticket. The next review checks the candidate on a private copy without issuing commands. The owner accepts the result only while it is current. The automatic schedule immediately requests a normal review. Manual callers must perform this review when `needs_review()` is true.
7. For confirmed completion or cancellation, verify the stopped State and the stationary footprint before closing the route. Persist the final mission first. Then use `closure_request` with the verified checkpoint version and command IDs. Release the binding after storage confirms closure. A failure or an uncertain checkpoint requires further reconciliation.

[RecoveryCycle](fleet/RecoveryCycle.cpp) verifies the command journal, the Dispatch inventory, the checkpoint and a live State. Rebuild Dispatch and Control with the same protobuf definitions. Apply Database migration 015 before using the service. Missing evidence keeps the affected rights protected.

### Running independent maps

Create one [PlanningRuntime](planning/include/planning/runtime/PlanningRuntime.hpp) on the single Control event thread. Pass the Control `io_context`, the validated `config.service.traffic` settings, a function that samples the Control clocks, and an error reporter that does not throw. Register each physically independent map once with `add`. Each map has one coroutine. All maps share a worker pool. A positive `planning_threads` sets its size at startup. With `auto`, use one fewer than the reported hardware thread count, with a minimum of one worker.

- Call `post` on the Control thread. It returns false for an unknown map or a closed receiver. A true return means the request entered the map queue. The owner processes updates and worker replies in arrival order.
- Use `Update` for short synchronous changes and reads. Keep the context reference inside the callback. Let the runtime start, finish and abandon calculations. The worker receives only immutable work and calculation options.
- On maps registered without a schedule, use `Assess` for traffic observations or a staged replacement. Use `Assign` to propose missions. Its selector runs on the owner and returns the pairs to consider. Only the completion result confirms changes. The owner samples the clocks at start and again before applying the result. A concurrent calculation request for a busy map returns `MapFailure::Running`. Input updates continue during a calculation.
- A worker exception releases the matching calculation and reaches the error reporter on the Control thread. Normal planning errors go to the request completion. Call `stop` before shutting down Control. It closes the receivers and discards queued requests and late replies without invoking their callbacks. Destroy the runtime before the Control event context. Destruction waits for calculations already in progress.

### Scheduling by events and deadlines

Supply `AutomaticPlanning` to `add` for an event-driven map. Use the same snapshot settings for observations, traffic and mission selection. On these maps `post` accepts only `Update`. The [map owner](planning/runtime/ScheduledMap.cpp) issues calculation requests.

1. Call `post_state` on the Control thread. It captures the arrival clocks and routes the State by map ID. The owner processes each observation and calls its handler before reading the next message. Use the handler to record individual transitions and confirmations. A duplicate or late State leaves the observation unchanged. A refresh with unchanged facts can extend freshness without another search.
2. Apply queue, access, command and environment changes through `Update`. The [schedule](planning/maps/ReviewSchedule.cpp) queues one start marker behind the messages already received. During a calculation it retains one request for the next pass. The owner processes all updates in order and builds the next snapshot when the worker slot is free.
3. Review traffic or a staged replacement before selecting missions. Enable selection by supplying a mission policy, a selector and a completion handler. A successful binding requests another traffic review. An unfinished selection with a saved checkpoint can resume at a control check.
4. The per-map timer uses the earliest future robot deadline, observation expiry or periodic check. The YAML setting `planning_review_interval_ms` defaults to 200 ms. The aggregate core deadline also includes a heartbeat. Use individual motion and plan deadlines to distinguish these causes. A check alone neither starts a full search nor cancels work. Deadlines at the snapshot time have already been considered. Expiry preserves existing rights until the owner can reconcile them.

[Automation](control/Automation.cpp) submits parking, charging and clearance jobs through the same catalog. Enable them individually in the site configuration. The charging stop RPC verifies the robot, session, location and State header again in Dispatch. Only a later State confirms the charging outcome. The station remains occupied until the robot clears it.

### Measuring the planning cycle

Call [PlanningRuntime::measurements](planning/include/planning/runtime/PlanningRuntime.hpp) on the Control thread. It returns a copy of the [totals](planning/include/planning/metrics/PlanningMetrics.hpp) for one map ID, or an empty optional for an unknown map. Each series stores a count, total, minimum, maximum and last value. Check the count before using a value. Compare runs with the same input load and map settings.

- `observations.states` classifies messages delivered to the map. For each changed State, `state_to_decision` runs from arrival in Control to acceptance of the next current traffic result. A batch contributes one sample per change, including the time spent waiting for older work. Refreshes, duplicates, rejected messages and out-of-order messages have separate counters. An obsolete result leaves changes pending. Map replacement moves pending changes to `superseded`.
- `workload` separates traffic, decision validation, map replacement and assignment. `pool_wait` runs from submission to worker start. `worker_time` covers the entire job on the worker. For traffic, `core_time` covers the decision or validation call inside that job. Assignment uses the existing selection time including route estimates. These intervals overlap. Use `std::chrono::duration_cast` to display steady-clock durations. A custom `worker_clock` must support concurrent calls. A clock failure skips the affected measurement.
- `search` includes the work of obsolete traffic reviews. `extension_checks` counts robots with a confirmed execution whose boundary was reconsidered. A group reports `branch_limit_reached` when PBS runs out of branches with work left. A limit in the individual route search has a separate meaning.
- `proposals` counts new rights proposed by current reviews. `remaining_m` records the distance left on the previous base at each proposed extension, including a changed continuation. `outdated_proposals`, `revalidated` and `deferred` are separate. Count confirmed movement separately from proposals.
- `observations.waits` starts a stop when a fresh State and confirmed progress agree on a robot waiting at its base boundary. A later observation with a confirmed longer base ends the interval. Expiry, loss of verification, an operation, charging or an interruption breaks the interval. Only completed intervals contribute to `until_extension`. Wait and State latencies use milliseconds.

The [load scenarios](planning/tests/test_planning_load.cpp) use independent routes for 10, 20, 50 and 100 robots. The [timing scenarios](planning/tests/test_planning_metrics.cpp) use controlled clocks. They check accounting and event order. Measure throughput and response times separately with FMS and robot simulators.

The `fleet_control_planning_tests` target covers the coordinator, adapters, observation history, snapshots, assignment, joint movement, selective base review, map isolation and shutdown. The [nine editor maps](planning/tests/maps) are copies of the COMPASS FMS UI fixtures from `tests/fixtures/node-traffic/maps` at `8ea89a3`. To work on this boundary in isolation, use the `fleet_control/planning` directory as the CMake source. This build requires CMake 3.21 or later, C++23, Boost headers, nlohmann_json and Catch2 3 for tests. The full build also checks the protobuf inputs in `fleet_control_unit` and State evidence in `fleet_dispatch_unit`.

### Planning scenarios with simulated Dispatch

The [mission scenarios](scenarios/test_mission_cycle.cpp) run the automatic Control map loop with both planning libraries and the same protobuf adapter as the service. They submit a mission to the queue and observe the actual assignment, reservations and outgoing commands. The [Dispatch double](scenarios/DispatchDouble.cpp) accepts the wire requests. The [scenario driver](scenarios/PlanningScenario.cpp) keeps the command journal in memory and controls delivery order and timestamps. These tests run without a broker, database or gRPC server. The cancellation input stands in for the external service handler.

The route has two 4 m edges, a 3 m base target and a 2 m extension threshold. The first grant reaches B. If the robot confirms the order at A, the next guaranteed State can be at B, so Control can already request the extension to C. Another scenario delivers the first confirmation at B. The timing checks use a simulated clock. Measure system performance on the stand.

Configure the root project with `FMS_BUILD_TESTS=ON`. After the full build, select these scenarios with `ctest --test-dir cmake-build-debug -L '^planning_e2e$' --output-on-failure --no-tests=error`. The target is `fleet_control_planning_scenarios`.

## Build

Run the commands from the repository root. For the first build, set `VCPKG_ROOT` to your vcpkg installation and configure the build directory:

```bash
cmake -S . -B cmake-build-debug -DCMAKE_BUILD_TYPE=Debug \
  -DCMAKE_TOOLCHAIN_FILE="$VCPKG_ROOT/scripts/buildsystems/vcpkg.cmake"
```

Once configured, build the service:

```bash
cmake --build cmake-build-debug --target fleet_control -j 4
```

## Run

Start [fleet_database](../fleet_database/README.md) and [fleet_dispatch](../fleet_dispatch/README.md), then launch fleet_control in a separate terminal:

```bash
./cmake-build-debug/fleet_control/fleet_control --config deploy/fms_config.yaml
```

Prepare the [site settings](../deploy/README.md) first. Add `--check-config` to validate them offline. Control reads battery limits from the robot passport and the minimum gap from the traffic settings. Use `--trace-missions ID1,ID2` for a test replay.

Check the connections from another terminal with the configured HTTP port.

```bash
curl -sS http://127.0.0.1:8003/api/health
```

A healthy service returns `"status":"OK"`. If the status is `DEGRADED`, the `services` field shows which connection needs attention.

To run all four services together, see the [test stand guide](../deploy/README.md).
