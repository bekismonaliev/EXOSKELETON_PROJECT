# Graph Report - EXOSKELETON_PROJECT  (2026-12-10)

## Corpus Check
- Corpus is ~19,770 words - fits in a single context window. You may not need a graph.

## Summary
- 305 nodes · 625 edges · 12 communities (11 shown, 1 thin omitted)
- Extraction: 92% EXTRACTED · 6% INFERRED · 2% AMBIGUOUS · INFERRED: 35 edges (avg confidence: 0.84)
- Token cost: 410,400 input · 0 output

## Community Hubs (Navigation)
- Docs, Known Issues & OpenSim Plan
- Original HIL 3D Demo
- Legacy HIL 3D Demo
- Core Simulation Pipeline
- exo Package Renderer
- Simulation Result Plots
- V3 Collision & Analysis (Incompatible)
- Controller Family
- OpenSim Reference Loader
- Energy Optimization (GA/PSO)
- V3 Leg Dynamics
- Human Profile Storage

## God Nodes (most connected - your core abstractions)
1. `Human_exoskeleton_hil.m (legacy)` - 49 edges
2. `Human_exoskeleton_hil.m (00_Original_Source)` - 49 edges
3. `Human_exoskeleton_hil()` - 18 edges
4. `Human_exoskeleton_hil()` - 17 edges
5. `Simulation_Manager()` - 15 edges
6. `launch()` - 12 edges
7. `refresh()` - 12 edges
8. `refresh()` - 12 edges
9. `OpenSim 4.6 integration plan (offline data source)` - 12 edges
10. `test_opensim_reference()` - 11 edges

## Surprising Connections (you probably didn't know these)
- `Joint_Configuration()` --conceptually_related_to--> `setup_project()`  [AMBIGUOUS]
  02_Exoskeleton_Model/Joint_Configuration.m → setup_project.m
- `drawSegment()` --semantically_similar_to--> `setTube()`  [INFERRED] [semantically similar]
  +exo/drawSegment.m → legacy/Human_exoskeleton_hil.m
- `gaitProfile()` --semantically_similar_to--> `gaitAngles()`  [INFERRED] [semantically similar]
  +exo/launch.m → legacy/Human_exoskeleton_hil.m
- `Human_exoskeleton_hil.m (legacy)` --semantically_similar_to--> `Human_exoskeleton_hil.m (00_Original_Source)`  [INFERRED] [semantically similar]
  legacy/Human_exoskeleton_hil.m → 00_Original_Source/Human_exoskeleton_hil.m
- `makeParams()` --references--> `Human_Parameters()`  [AMBIGUOUS]
  05_Simulation/Leg_Dynamics.m → 01_Human_Model/Human_Parameters.m

## Import Cycles
- None detected.

## Hyperedges (group relationships)
- **Core reduced-order simulation pipeline** — 05_simulation_simulation_manager_simulation_manager, 05_simulation_motion_generator_motion_generator, 03_control_algorithms_controller_manager_controller_manager, 04_energy_optimization_energy_calculation_energy_calculation, 04_energy_optimization_motor_model_motor_model, 06_results_results_manager_results_manager [EXTRACTED 1.00]
- **Compared controllers (PID, Impedance, MPC, Hybrid)** — 03_control_algorithms_pid_controller_pid_controller, 03_control_algorithms_impedance_controller_impedance_controller, 03_control_algorithms_mpc_controller_mpc_controller, 03_control_algorithms_hybrid_controller_manager_hybrid_controller_manager [INFERRED 0.85]
- **V3-copied modules incompatible with core API** — 04_energy_optimization_optimization_problem_optimization_problem, 05_simulation_leg_dynamics_leg_dynamics, 02_exoskeleton_model_collision_configuration_collision_configuration, 02_exoskeleton_model_joint_configuration_joint_configuration, 06_results_performance_analysis_performance_analysis [INFERRED 0.85]
- **+exo package render pipeline (config -> validate -> render primitives)** — _exo_launch_readconfig, _exo_defaultconfig_defaultconfig, _exo_validateconfig_validateconfig, _exo_rendermodel_rendermodel, _exo_drawsegment_drawsegment, _exo_drawellipsoid_drawellipsoid, _exo_drawring_drawring [EXTRACTED 1.00]
- **HIL timer-driven animation frame loop** — legacy_human_exoskeleton_hil_tick, legacy_human_exoskeleton_hil_updateframe, legacy_human_exoskeleton_hil_legangles, legacy_human_exoskeleton_hil_leggeom, legacy_human_exoskeleton_hil_drawleg, legacy_human_exoskeleton_hil_drawarm [EXTRACTED 1.00]
- **HIL torque and energy estimation flow** — legacy_human_exoskeleton_hil_computetorques, legacy_human_exoskeleton_hil_legangles, legacy_human_exoskeleton_hil_loadprofile, legacy_human_exoskeleton_hil_drawtorqueplot, legacy_human_exoskeleton_hil_updatemetrics [INFERRED 0.85]
- **Four controllers compared on same scenario** — claude_pid_controller, claude_impedance_controller, claude_mpc_controller, claude_hybrid_controller, claude_project_goal [EXTRACTED 1.00]
- **Score J built from energy, RMSE and human effort** — claude_score_j, claude_motor_energy_metric, claude_rmse_metric, claude_human_effort_metric [EXTRACTED 1.00]
- **OpenSim gait2354 offline reference flow** — claude_opensim_gait2354_ik, claude_opensim_inverse_dynamics, claude_opensim_grf_step_period, 05_simulation_opensim_reference_loader, 05_simulation_motion_generator, test_opensim_reference [EXTRACTED 1.00]
- **Time-domain PID/IMPEDANCE/MPC comparison (angle, torque, error)** — 06_results_controller_angle_comparison, 06_results_controller_torque_comparison, 06_results_controller_tracking_error [INFERRED 0.85]
- **Assistance sweep MPC vs Hybrid: energy, RMSE, peak torque** — metric_motor_energy, metric_rmse, metric_torque, concept_assistance_ratio [EXTRACTED 1.00]
- **HYBRID vs MPC tracking-error comparison** — 06_results_joint_rmse_comparison, controller_hybrid, controller_mpc, metric_rmse [EXTRACTED 1.00]
- **Angle/torque/electrical-power result panels** — 06_results_plots_20261115_000439, 06_results_plots_20261118_195718, 06_results_plots_electrical_power_estimate, metric_torque [INFERRED 0.95]

## Communities (12 total, 1 thin omitted)

### Community 0 - "Docs, Known Issues & OpenSim Plan"
Cohesion: 0.06
Nodes (40): README_Model_Status.md (Simscape model durumu), Full_Exoskeleton.slx unverified Simscape network, 03_Control_Algorithms README, PID/Impedance direct torque command on reduced plant, Motion_Generator_no_derivative(), motionAngles(), CHANGELOG.md (backup 2026-12-10), CLAUDE.md (backup 2026-12-10, pre-OpenSim-loader) (+32 more)

### Community 1 - "Original HIL 3D Demo"
Cohesion: 0.11
Nodes (49): Human_exoskeleton_hil.m (00_Original_Source), addField(), addHeader(), addLabel(), anthro(), applyVis(), buildScene(), computeTorques() (+41 more)

### Community 2 - "Legacy HIL 3D Demo"
Cohesion: 0.11
Nodes (49): Human_exoskeleton_hil.m (legacy), addField(), addHeader(), addLabel(), anthro(), applyVis(), buildScene(), computeTorques() (+41 more)

### Community 3 - "Core Simulation Pipeline"
Cohesion: 0.07
Nodes (31): Human_Parameters(), pick(), Energy_Calculation(), Motor_Model(), Hybrid_Simulation_Manager(), Motion_Generator(), Simulation_Manager(), Test_Manager() (+23 more)

### Community 4 - "exo Package Renderer"
Cohesion: 0.13
Nodes (18): defaultConfig(), drawEllipsoid(), drawRing(), drawSegment(), addHeader(), addNum(), animationStep(), closeApp() (+10 more)

### Community 5 - "Simulation Result Plots"
Cohesion: 0.17
Nodes (23): Controller Angle Comparison (PID/IMPEDANCE/MPC), Controller Torque Comparison (PID/IMPEDANCE/MPC), Controller Tracking Error (PID/IMPEDANCE/MPC), Energy Consumption Comparison (MPC vs HYBRID), Energy Optimization Graphs (Energy / RMSE / Peak Torque vs Assistance), Hybrid 100% Assist Ankle Torques (plot), Ankle torque saturation +/-45 Nm, Joint Tracking Error Comparison (MPC vs HYBRID) (+15 more)

### Community 6 - "V3 Collision & Analysis (Incompatible)"
Cohesion: 0.22
Nodes (13): Collision_Configuration(), groupMin(), mk(), segDist(), Joint_Configuration(), labelOf(), makePlots(), makeTable() (+5 more)

### Community 7 - "Controller Family"
Cohesion: 0.15
Nodes (7): Controller_Manager(), Hybrid_Controller_Manager(), Impedance_Controller(), MPC_Controller(), PID_Controller(), PID_Controller(), Stale All_Controller_Comparison.csv (pre PID fix)

### Community 8 - "OpenSim Reference Loader"
Cohesion: 0.27
Nodes (11): buildReference(), detectStride(), fourierBasis(), fourierBasisDeriv(), OpenSim_Reference_Loader(), pickCols(), readStorage(), sampleReference() (+3 more)

### Community 9 - "Energy Optimization (GA/PSO)"
Cohesion: 0.36
Nodes (6): Genetic_Optimization(), costFun(), Optimization_Problem(), setx(), withMotion(), PSO_Optimization()

### Community 10 - "V3 Leg Dynamics"
Cohesion: 0.71
Nodes (6): fwdDyn(), invDyn(), kin(), Leg_Dynamics(), makeParams(), Tmat()

## Ambiguous Edges - Review These
- `Human_Parameters()` → `makeParams()`  [AMBIGUOUS]
  05_Simulation/Leg_Dynamics.m · relation: references
- `Human_Parameters()` → `run_project()`  [AMBIGUOUS]
  run_project.m · relation: calls
- `Collision_Configuration()` → `Motion_Generator()`  [AMBIGUOUS]
  02_Exoskeleton_Model/Collision_Configuration.m · relation: references
- `Joint_Configuration()` → `setup_project()`  [AMBIGUOUS]
  02_Exoskeleton_Model/Joint_Configuration.m · relation: conceptually_related_to
- `Genetic_Optimization()` → `Optimization_Problem()`  [AMBIGUOUS]
  04_Energy_Optimization/Optimization_Problem.m · relation: calls
- `Optimization_Problem()` → `PSO_Optimization()`  [AMBIGUOUS]
  04_Energy_Optimization/Optimization_Problem.m · relation: calls
- `Optimization_Problem()` → `Motion_Generator()`  [AMBIGUOUS]
  04_Energy_Optimization/Optimization_Problem.m · relation: calls
- `Optimization_Problem()` → `Simulation_Manager()`  [AMBIGUOUS]
  04_Energy_Optimization/Optimization_Problem.m · relation: calls
- `costFun()` → `Simulation_Manager()`  [AMBIGUOUS]
  04_Energy_Optimization/Optimization_Problem.m · relation: calls
- `Simulation_Manager()` → `metrics()`  [AMBIGUOUS]
  06_Results/Performance_Analysis.m · relation: references
- `V3-copied files incompatible with main core` → `GA (evolutionary) and basic PSO optimization`  [AMBIGUOUS]
  README.md · relation: conceptually_related_to
- `Energy Consumption Comparison (MPC vs HYBRID)` → `Energy Optimization Graphs (Energy / RMSE / Peak Torque vs Assistance)`  [AMBIGUOUS]
  06_Results/Energy_Optimization_Graphs.png · relation: semantically_similar_to

## Knowledge Gaps
- **18 isolated node(s):** `project_config.mat`, `smoke_tests.csv`, `automated_tests.csv`, `validation_report.csv`, `run_<stamp>.mat / metrics_<stamp>.csv / plots_<stamp>.png` (+13 more)
  These have ≤1 connection - possible missing edges or undocumented components. (Counts symbols only; 43 node(s) total have ≤1 connection when file, concept and rationale nodes are included.)
- **1 thin communities (<3 nodes) omitted from report** — run `graphify query` to explore isolated nodes.

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `Human_exoskeleton_hil.m (legacy)` connect `Legacy HIL 3D Demo` to `Original HIL 3D Demo`?**
  _High betweenness centrality (0.114) - this node is a cross-community bridge._
- **What connects `project_config.mat`, `smoke_tests.csv`, `automated_tests.csv` to the rest of the system?**
  _18 weakly-connected nodes found - possible documentation gaps or missing edges._
- **Should `Docs, Known Issues & OpenSim Plan` be split into smaller, more focused modules?**
  _Cohesion score 0.06285714285714286 - nodes in this community are weakly interconnected._
- **Why does `Human_exoskeleton_hil.m (00_Original_Source)` connect `Original HIL 3D Demo` to `Legacy HIL 3D Demo`?**
  _High betweenness centrality (0.098) - this node is a cross-community bridge._
- **Should `Original HIL 3D Demo` be split into smaller, more focused modules?**
  _Cohesion score 0.1096938775510204 - nodes in this community are weakly interconnected._

### Low-confidence Hints
_AMBIGUOUS edges — the extractor was unsure. Verify before acting on these._

- **What is the exact relationship between `Human_Parameters()` and `makeParams()`?**
  _Edge tagged AMBIGUOUS (relation: references) - confidence is low._
- **What is the exact relationship between `Human_Parameters()` and `run_project()`?**
  _Edge tagged AMBIGUOUS (relation: calls) - confidence is low._