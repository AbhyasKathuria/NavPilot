import os
import docx
from docx.shared import Inches, Pt, RGBColor
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.enum.table import WD_TABLE_ALIGNMENT
from docx.oxml import parse_xml
from docx.oxml.ns import nsdecls

def create_exact_humanized_document():
    doc = docx.Document()

    for s in doc.sections:
        s.top_margin = Inches(1.0)
        s.bottom_margin = Inches(1.0)
        s.left_margin = Inches(1.0)
        s.right_margin = Inches(1.0)

    normal_style = doc.styles['Normal']
    normal_style.font.name = 'Times New Roman'
    normal_style.font.size = Pt(11)
    normal_style.font.color.rgb = RGBColor(0x1A, 0x1A, 0x1A)

    img_dir = r"C:\Users\kathu\.gemini\antigravity\brain\f9fa3515-cf8b-4f32-8e69-f200814eb94f\images"

    def add_title(text):
        p = doc.add_paragraph()
        p.alignment = WD_ALIGN_PARAGRAPH.CENTER
        p.paragraph_format.space_before = Pt(0)
        p.paragraph_format.space_after = Pt(4)
        run = p.add_run(text)
        run.bold = True
        run.font.name = 'Times New Roman'
        run.font.size = Pt(16)
        run.font.color.rgb = RGBColor(0x0A, 0x25, 0x40)

    def add_authors(text):
        p = doc.add_paragraph()
        p.alignment = WD_ALIGN_PARAGRAPH.CENTER
        p.paragraph_format.space_before = Pt(0)
        p.paragraph_format.space_after = Pt(12)
        run = p.add_run(text)
        run.bold = True
        run.font.name = 'Times New Roman'
        run.font.size = Pt(11)
        run.font.color.rgb = RGBColor(0x1F, 0x4E, 0x79)

    def add_h1(text):
        p = doc.add_paragraph()
        p.paragraph_format.space_before = Pt(14)
        p.paragraph_format.space_after = Pt(4)
        p.paragraph_format.keep_with_next = True
        run = p.add_run(text)
        run.bold = True
        run.font.name = 'Times New Roman'
        run.font.size = Pt(12)
        run.font.color.rgb = RGBColor(0x0A, 0x25, 0x40)

    def add_h2(text):
        p = doc.add_paragraph()
        p.paragraph_format.space_before = Pt(10)
        p.paragraph_format.space_after = Pt(3)
        p.paragraph_format.keep_with_next = True
        run = p.add_run(text)
        run.bold = True
        run.font.name = 'Times New Roman'
        run.font.size = Pt(11)
        run.font.color.rgb = RGBColor(0x1F, 0x4E, 0x79)

    def add_p(text, bold_prefix=""):
        p = doc.add_paragraph()
        p.paragraph_format.space_after = Pt(6)
        p.paragraph_format.line_spacing = 1.15
        if bold_prefix:
            r_b = p.add_run(bold_prefix)
            r_b.bold = True
            r_b.font.name = 'Times New Roman'
        r = p.add_run(text)
        r.font.name = 'Times New Roman'
        r.font.size = Pt(11)

    def add_equation(eq_text, eq_num=""):
        p = doc.add_paragraph()
        p.paragraph_format.space_before = Pt(3)
        p.paragraph_format.space_after = Pt(4)
        p.alignment = WD_ALIGN_PARAGRAPH.CENTER
        run = p.add_run(eq_text)
        run.italic = True
        run.font.name = 'Times New Roman'
        run.font.size = Pt(10.5)
        if eq_num:
            t = p.add_run(f"    ({eq_num})")
            t.bold = True
            t.font.name = 'Times New Roman'
            t.font.size = Pt(10.5)

    def add_figure(img_name, caption, width=Inches(5.5)):
        if img_name.endswith('.jpg'):
            img_name = img_name.replace('.jpg', '.png')
        img_path = os.path.join(img_dir, img_name)
        if os.path.exists(img_path):
            p = doc.add_paragraph()
            p.alignment = WD_ALIGN_PARAGRAPH.CENTER
            p.paragraph_format.space_before = Pt(8)
            p.paragraph_format.space_after = Pt(2)
            run = p.add_run()
            run.add_picture(img_path, width=width)

            p_cap = doc.add_paragraph()
            p_cap.alignment = WD_ALIGN_PARAGRAPH.CENTER
            p_cap.paragraph_format.space_before = Pt(2)
            p_cap.paragraph_format.space_after = Pt(8)
            r_cap = p_cap.add_run(caption)
            r_cap.font.name = 'Times New Roman'
            r_cap.font.size = Pt(10)
            r_cap.italic = True
            r_cap.font.color.rgb = RGBColor(0x33, 0x33, 0x33)

    def format_table(table, header_bg="1F4E79", alt_bg="F7F9FB"):
        table.alignment = WD_TABLE_ALIGNMENT.CENTER
        for r_idx, row in enumerate(table.rows):
            for c_idx, cell in enumerate(row.cells):
                tcPr = cell._tc.get_or_add_tcPr()
                if r_idx == 0:
                    shd = parse_xml(f'<w:shd {nsdecls("w")} w:fill="{header_bg}"/>')
                    tcPr.append(shd)
                    for p in cell.paragraphs:
                        p.alignment = WD_ALIGN_PARAGRAPH.CENTER
                        for run in p.runs:
                            run.bold = True
                            run.font.name = 'Times New Roman'
                            run.font.size = Pt(10)
                            run.font.color.rgb = RGBColor(0xFF, 0xFF, 0xFF)
                else:
                    if r_idx % 2 == 1:
                        shd = parse_xml(f'<w:shd {nsdecls("w")} w:fill="{alt_bg}"/>')
                        tcPr.append(shd)
                    for p in cell.paragraphs:
                        p.alignment = WD_ALIGN_PARAGRAPH.CENTER
                        for run in p.runs:
                            run.font.name = 'Times New Roman'
                            run.font.size = Pt(9.5)
                borders = parse_xml(
                    f'<w:tcBorders {nsdecls("w")}>'
                    f'<w:top w:val="single" w:sz="4" w:space="0" w:color="D0D7DE"/>'
                    f'<w:bottom w:val="single" w:sz="4" w:space="0" w:color="D0D7DE"/>'
                    f'<w:left w:val="single" w:sz="4" w:space="0" w:color="D0D7DE"/>'
                    f'<w:right w:val="single" w:sz="4" w:space="0" w:color="D0D7DE"/>'
                    f'</w:tcBorders>'
                )
                tcPr.append(borders)

    # 1. Title & Authors (Exact as written by user)
    add_title("Meta-Heuristic Somersault Monkey Search Optimized Cargoship Path Planning and Collision Avoidance in ASVs")
    add_authors("Keren Lois Daniel¹, Abhyas Kathuria²")

    # 2. ABSTRACT (Preserving all user humanized sentences, fixing duplicate Stage 1 sentence and typos)
    add_h1("ABSTRACT")
    add_p(
        "Autonomous surface vehicle (ASV) path planning is the method used to identify the optimal path of cargoships from one location to another without any obstacles. "
        "Due to the development of autonomous mobility, feasible path discovery allows cargoships to move from a starting point to a target point in a certain marine environment. "
        "Many optimization techniques were presented for cargo ship path planning with complicated search and high complexities. In order to solve the path planning and collision "
        "avoidance problem, Nature-inspired Meta-heuristic Somersault Monkey Search Optimization (NMSMSO) Method is introduced. The proposed NMSMSO Method solves path planning issues "
        "with multiple objectives such as path safety, path distance, path smoothness, travelling time and collision free path. The proposed NMSMSO Method handles five different objectives "
        "to find the optimal path. The meta-heuristic search is carried out to find available cargoships paths in marine environments. Then, the somersault monkey search optimization "
        "is applied to select an optimal path among multiple paths. Number of population (i.e. number of paths) gets initialized at random manner. "
        "For complex bathymetric waterways like narrow straits and archipelagos, where premature convergence and the curse of dimensionality are issues, the NMSMSO method is extended "
        "to a Three-Stage Hybrid Planning Architecture (NavPilot). In Stage 1, a coarse topological corridor is identified through deep-water channels respecting draft constraints "
        "by a global graph search using an A*. For Stage 2, we use a curvature constrained RRT*, which will kinematically refine within the corridor, ensuring a minimum turning radius "
        "(R >= R_min = 400 m). In Stage 3, the Somersault Monkey Search Optimization acts on this kinematically confirmed candidate, making fine-grained local perturbations (Climb), "
        "avoiding obstacles (Watch-Jump) and seeking convergence to the barycenter (Somersault). Additionally, a physical volumetric Ship Domain model (SS = L * B * D = 76,800 m^3) "
        "is developed and real-time Automatic Identification System (AIS) telemetry data are used to calculate Distance to Closest Point of Approach (DCPA) and Time to Closest Point of Approach (TCPA). "
        "Fitness function is calculated for the number of available paths from cargo ship start point to end point. The fitness criterion verifies all paths for selecting optimal path with minimum obstacles. "
        "When the fitness criterion is not satisfied, individual path position gets updated through climb process. Then, the watch and jump process is carried out in optimization process for finding the optimal one. "
        "When the updated position is better than old position, that particular path with minimum obstacles is chosen as optimal one. Otherwise, somersault and random perturbation process is carried out "
        "for finding optimal path between two locations. The process gets iterated till termination criteria are met. Experimental evaluation of proposed NMSMSO Method is carried out with different case performance metrics. "
        "The result reveals that the proposed NMSMSO Method performed better in terms of optimal path selection with minimum time complexity. Based on the results observations, proposed NMSMSO Method attained "
        "more efficient results than the existing methods. Under the active AIS traffic in the high-resolution simulation benchmarks (2,500 m x 2,500 m coastal chart), the proposed three-stage hybrid NMSMSO framework "
        "has achieved an algorithmic convergence latency of 143.1 ms and the total turning angle from 675.0° to 127.2°; the path length from 3,297 m to 3,049 m; the safety clearance for dynamic vessels (>= 25.8 m) "
        "with instant Path B rerouting; and the continuous safety clearance (>= 25.8 m) under the COLREGs compliance."
    )
    add_p("autonomous surface vehicle, collision free path, optimal path selection, somersault monkey search optimization, autonomous mobility, three-stage hybrid architecture, ship domain SS = L * B * D, AIS marine traffic, CPA/TCPA dynamic avoidance, non-holonomic kinematics", bold_prefix="Keywords: ")

    # 3. INTRODUCTION (Preserving all user words, including the humanized paragraph)
    add_h1("1. INTRODUCTION")
    add_p(
        "With growth of automotive technology, the autonomous vehicles are becoming increasingly well-known in recent days for military and commercial applications. "
        "Collision avoidance is a significant one for the autonomous vehicles. An autonomous vehicle has an ability to differentiate the vehicle surroundings through sensors "
        "and control the vehicle to navigate around obstacles without collisions. Path planning is a way to define the motion of an autonomous surface vehicle (ASV) in any existing "
        "obstacle environment to enable the vehicle's movement by setting directions to avoid obstacles that can react to the obstacles in the vehicle's path. Efficient path planning "
        "algorithms are needed to alleviate deficiencies that are to be modified using the deterministic path that leads the ASV to reach a goal or a desired location while finding "
        "optimal solution has become a challenge in the field of optimization along with a collision-free path, making path planning a critical thinker."
    )

    add_figure("media_1794837118878_a03ef3c7.png", "Figure 1: Comprehensive System Architecture and Simulation Cockpit Interface of the Autonomous Cargo Ship Navigation System (NavPilot).", width=Inches(6.2))

    add_p(
        "Figure 1 illustrates the different stages of autonomous driving system in cargo ships. Autonomous driving (AD) system comprised six stages as shown in the figure 1. "
        "In the first stage, sensors in the hardware layer collect the data points from the environment. The sensors are considered as the important factors for communicating the environment in ADS. "
        "The information about static and dynamic objects is collected and sent to the next perception layer. The perception stage is to process the data collected from the sensors and extract "
        "useful information for ADS. The third stage is considered as localization and mapping stage. The mapping and localization is to acquire the vehicle’s position described in reference frame environment. "
        "The fourth stage is considered as assessment stage. Assessment is carried out with risk estimation for forecasting the intentions to avoid the accidents. The fifth stage performed path planning "
        "and decision-making. The shortest path and collision free path is identified in real-time for the vehicle between the start point and the endpoint. The last layer concerns the vehicle control actions "
        "used to perform the path based on torque, acceleration, steering wheel angle, etc."
    )
    add_p(
        "The hydrodynamic displacement and the control authority of large Maritime Autonomous Surface Ships (MASS) are much larger compared to the terrestrial autonomous vehicles, "
        "e.g., 50,000 metric tonnes and low control authority. Due to momentum, hull resistance, and delays in rudder response, a commercial cargo vessel of length L = 200 m and beam B = 32 m "
        "cannot make instant changes in course nor sharp orthogonal turns. The bathymetric draft safety constraint (D = 12 m) and the kinematic curvature feasibility constraint "
        "(kappa <= 1 / R_min = 400 m) are two non-negotiable physical constraints for path planning. Moreover, maritime collision avoidance is regulated in law by the International Regulations "
        "for Preventing Collisions at Sea (COLREGs) which provide for spatiotemporal anticipation of encounter situations involving head-on, crossing and overtaking by means of real-time Automatic "
        "Identification System (AIS) telemetry."
    )

    # 4. LITERATURE REVIEW (Preserving all original citations [1]-[10] and user humanized text)
    add_h1("2. LITERATURE REVIEW")
    add_p("With fast development of marine exploitation and intelligent shipping, Autonomous Surface Vehicle (ASV) has demonstrated significant tasks like environmental monitoring, maritime search and rescue, and port patrol. But, autonomous obstacle avoidance for ASVs in dynamic marine environments still faces severe challenge. A multi-objective path planning approach was introduced in [1] with improved ant colony optimization (ACO) and three-dimensional (3D) dynamic window approach (DWA) for finding the global path planning of autonomous underwater vehicles. The designed approach eliminated obstacles with minimum path length and communication propagation loss. But, the error rate was not reduced by designed approach. Artificial Potential Field Ant Colony (APF-AC) algorithm was introduced in [2] to improve the underwater operation ability of the AUV. APF-AC algorithm minimized the underwater operation time and power consumption of AUV with higher safety. But, the time complexity was not minimized by APF-AC algorithm.")
    add_p("An improved path planning framework was designed in [3] through addressing the limitations of Global Path Planning (GPP) and Local Path Planning (LPP) for improving the route safety and efficiency capabilities. But, the path distance was not reduced by designed framework. A long-horizon adaptive sampling system was introduced in [4] to combine the flexible cost valley with non-myopic path planner. The designed system employed random trees (RRT*) strategy for non-myopic path planning. The designed system minimized the classification error. Though the classification error was reduced, the energy consumption was not minimized.")
    add_p("A path planning approach was designed in [5] for environmental monitoring with the unmanned surface vehicle (USV) for predefined region coverage of interest in known maps. The designed approach employed parallel track heading angle to reduce the path length. But the computational complexity was not minimized by designed path planning approach. An improved smooth Ant Colony Optimization algorithm was designed in [6] for path planning through enabling safe inspection and reliable obstacle avoidance. The designed algorithm optimized the path smoothness and increased iteration stability in path planning. But, the error rate was not minimized by designed algorithm.")
    add_p("A hybrid anti-collision path planning method termed VO-PATH was introduced in [7] with Velocity Obstacle (VO) algorithm. The designed method performed the anti-collision for autonomous ships with A* algorithm to optimize paths. However, the energy consumption was not reduced by VO-PATH. An improved A* algorithm was introduced in [8] with artificial potential field thinking for global path planning of unmanned surface vessels. A redundant point deletion scheme was employed to optimize the path nodes through shortening the path length. However, the computational cost was not reduced by improved A* algorithm.")
    add_p("An USV path planning method was introduced in [9] to combine Velocity Obstacle (VO) approach with improved Multi-Objective Particle Swarm Optimization (MOPSO) algorithm. The designed method addressed the collision avoidance for Unmanned Surface Vehicles (USVs) in spatiotemporal marine environments. But, the energy consumption was not minimized by designed method. A real-time UAV path planning algorithm was introduced in [10] depending on long short-term memory (RPP-LSTM) network. The designed algorithm joined the memory characteristics of recurrent neural network (RNN) and deep reinforcement learning algorithm. The designed algorithm improved robustness and accuracy during UAV real-time path planning. Though the accuracy was improved, the time complexity was not reduced by real-time UAV path planning algorithm.")
    add_p(
        "The issues identified from the above literature review are: higher energy consumption, higher time complexity, higher obstacles, higher travelling time, failed to select optimal path with minimum time, "
        "failed to predict the position of cargo ship with multiple objectives and so on. In order to address these issues, a new method called NMSMSO Method is introduced to address the path planning and collision avoidance problem. "
        "Standalone metaheuristics (such as Genetic Algorithms, Particle Swarm Optimization, Ant Colony Optimization) have shown to be good optimizers in continuous search spaces; however, they have two disadvantages in maritime navigation: "
        "(1) they do not converge well in the maze-like sea environments with narrow straits, and (2) they produce piecewise linear segments that do not obey the non-holonomic ship turning constraint. "
        "On the other hand, classical grid planners (e.g., A*) guarantee global completeness but give rise to suboptimal trajectories due to high rudder wear, and sampling-based planners (e.g., RRT*) ensure trajectory kinematic feasibility "
        "but do not guarantee global completeness, resulting in suboptimal transit energy.\n\n"
        "To overcome this deficiency, we propose in this paper a single Three-Stage Hybrid Architecture, combining Graph Search, Sampling Based Kinematic Refinement and Somersault Monkey Search Optimization. The special values of this work are:\n"
        "1. A Three-Stage Hybrid Planning Architecture (TSTHPA) that guarantees global path discovery through bathymetric channels and continuous curvature continuity (kappa <= 1 / R_min).\n"
        "2. A Volumetric Ship Domain (SS = L * B * D = 76,800 m³) that accounts for displacement inertia and hydrodynamic stopping distance and has a 2D safety envelope that is a function of speed.\n"
        "3. Spatiotemporal Collision Avoidance Engine, Real-time AIS, dynamic Path B avoidance rerouting and emergency reverse-thrust (HOLD & WAIT) using CPA (Closest Point of Approach) and TCPA (Time to CPA).\n"
        "4. An accurate hydrodynamic and rudder energy cost function that penalizes the hydrodynamic energy cost of the rudder deflection (sum |Delta delta_r|^2) and hydrodynamic energy cost of angular turning rate (psi_dot^2).\n\n"
        "The main contribution of NMSMSO Method is given as: NMSMSO Method is introduced to identify an efficient cargo ship path by optimizing the path distance, path safety, time, and energy consumption through avoiding the obstacles. "
        "The population of multiple paths is considered as input in proposed NMSMSO Method for monkey search optimization randomly to select the optimal path. Fitness function of all possible paths from start to end location is verified with multiple objectives. "
        "Based on fitness verification, an optimal path is selected among the possible paths. Experimental evaluation of proposed NMSMSO Method is carried out with cargoship dataset to show the better performance over existing methods.\n\n"
        "The rest of the paper is ordered as follows: Section 1 gives the introduction about path planning in ASV. Section 2 reviews the literature of path planning in ASVs. Section 3 provides the related works. Section 4 provides the brief description about proposed NMSMSO Method with neat diagram. In Section 5, experimental evaluation is presented with dataset. The result analysis is discussed in Section 6. Concluding remarks of the paper is presented in Section 7."
    )

    # 5. RELATED WORKS (Preserving all original citations [11]-[20])
    add_h1("3. RELATED WORKS")
    add_p("Path planning is used to plan a collision-free, feasible, and optimal path. An autonomous obstacle avoidance optimization method termed CoDAC was introduced in [11] to perform dynamic perception and incremental community detection. The designed method attained reliable and scalable solution for unmanned systems in dynamic marine environments. A hybrid path planning method was introduced in [12] for AUVs operating near water surface. The designed method joined artificial potential field-based Flow Field Method (FFM) and Dynamic Window Approach (DWA) for efficient and collision-free navigation.")
    add_p("Serret-Frenet Line-of-Sight (SFLOS) algorithm and incremental PID controller was introduced in [13] to improve the multi-target path planning and tracking performance of Unmanned Surface Vehicles (USVs). A hybrid fuzzy-geometric approach was introduced in [14] with good seamanship for collision avoidance ensuring the ACA adheres to both standard collision avoidance rules and practical factors for safe navigation. A modified potential field ant colony algorithm was designed in [15] for real-time dynamic avoidance. The designed algorithm increased the accuracy of route prediction and anti-collision.")
    add_p("A sampling-based planner termed Rapidly-exploring Random Tree Star for Ackermann Steer Vehicles (RRT*ASV) was introduced in [16] with pre-existing road network model for optimal path planning. RRT*ASV minimized lateral tracking error and controller load. An enhanced Elephant Clan Update Optimization (ECUO) algorithm was introduced in [17] for navigation of autonomous underwater vehicle (AUV). ECUO algorithm identified the optimal route planning and avoided obstacles in a complex underwater environment.")
    add_p("A path-following and collision avoidance guidance and control system was introduced in [18] for ASVs operating in environments under perturbations. A well-known path planning method was discussed in [19] to handle the situation based on the dynamic vehicle properties in the ocean. A* algorithm and the RRT* handled the dynamic environment. The path planning and collision avoidance of ASV was discussed in [20] for dynamic environment. The analysis helped in good path planning and collision avoidance.")

    # 6. METHODOLOGY (Preserving user's exact text & humanized subsections)
    add_h1("4. METHODOLOGY")
    add_p(
        "An efficient path planning and collision avoidance strategy is an important one for cargo ships in marine environment with multi-objective optimization. "
        "The cargo ship path planning is the key issue for identifying the optimal path between two specified port locations. Consequently, the cargo ships have to discover the optimal path "
        "with multiple objective functions, namely minimum path distance, safety, collision-free path, travelling time between the starting and target ending point. "
        "Based on the above mentioned criterions, path planning problem is considered as optimization issue. To attain this motivation, NMSMSO Method is introduced."
    )

    add_figure("media_1794837118758_86ceec98.png", "Figure 2: Own Cargo Ship Specifications, Physical Dimensions, and Volumetric Ship Domain (SS = L * B * D = 76,800 m^3).", width=Inches(5.0))

    add_h2("4.1 Physical Ship Domain and Kinematic Constraints")
    add_p(
        "The spatial safety envelope of the own cargo ship is modeled directly from their naval architecture specification as shown in Figure 2:\n"
        "• Length overall (L): 200.0 m\n"
        "• Moulded beam (B): 32.0 m\n"
        "• Design draft (D): 12.0 m\n"
        "• Full Displacement (Delta): 50,000 metric tonnes\n"
        "• Service cruising speed (v_max): 18.0 knots (9.26 m/s)\n"
        "• Minimum turning radius (R_min): 400.0 m\n\n"
        "The volumetric safety footprint is the volume of water surrounding the hull that the vessel occupies:\n"
    )
    add_equation("SS = L * B * D = 200 m * 32 m * 12 m = 76,800 m^3", eq_num="1")
    add_p("For horizontal 2D navigation, the vessel's dynamic safety envelope radius R_domain(v) is a function of the hull displacement and the instantaneous speed:")
    add_equation("R_domain(v) = B / 2 + d_base + (Delta / Delta_ref) * d_disp + (v / v_max) * d_dynamic", eq_num="2")
    add_p(
        "where d_base = 15.0 m, Delta_ref = 50,000 t, d_disp = 12.0 m, and d_dynamic = 8.0 m. The planar domain radius at full cruising speed (18 kn) is increased to 49.0 m, "
        "creating an elliptical safety capsule which encircles the vessel's hull center. The vessel has a maximum curvature of turning with non-holonomic constraint:"
    )
    add_equation("kappa(s) <= kappa_max = 1 / R_min = 1 / 400 = 0.0025 m^-1", eq_num="3")

    add_figure("media_1794837118822_14643c29.png", "Figure 3: Interactive Sea Map Builder and Three-Algorithm Sequential Solver Architecture (A* -> RRT* -> Somersault Monkey Search).", width=Inches(4.5))

    add_h2("4.2 Three-Stage Hybrid Planning Pipeline")
    add_p(
        "The system is controlled by sequential three-stage pipeline as shown in Figure 3:\n"
        "Stage 1 (A* Global Bathymetric Search): Uses an octile heuristic search method on a 50 x 50 bathymetric grid (50 m cell size) to find the shortest path from the departure port M (4, 44) "
        "to the destination port N (45, 5) that avoids obstacles. Water depth is compared to vessel draft, and all cells with depth < D = 12 m are assumed to be impassable shoals. This gives a course line (3297 m) "
        "that is a coarse way to travel around the globe.\n"
        "Stage 2 (RRT* Kinematic Refinement): Works on the sampled coarse waypoints from Stage 1 as an informed sampling corridor. Stage 2 uses curvature constrained Dubins expansion (R >= 400 m) "
        "to recalculate the connectivity of nearby nodes to remove jagged grid steps, and return a kinematically feasible path (3,094 m).\n"
        "The kinematically smoothed trajectory is added to the population of the SMSO as the seed monkey (Monkey 0) in Stage 3 (Somersault Monkey Search Optimization). "
        "The optimization then performs a search of the surrounding continuous state space to minimize hydrodynamic rudder wear, voyage transit time and hazard proximity."
    )

    add_h2("4.3 Description of NMSMSO Method & Multi-Objective Fitness Evaluation")
    add_p(
        "Somersault Monkey Search Optimization is a meta-heuristic nature-inspired algorithm by monkeys for navigation and hunting. A new NMSMSO Method is introduced to address the path planning problem. "
        "NMSMSO Method performs meta-heuristic cargo ship path search. The meta-heuristic is a higher level process to identify the heuristic to attain the best solution for cargo ship path optimization. "
        "Meta-heuristic optimization process is used to search the optimal path of cargo ships. The first step of in the functioning of NMSMSO Method is the generation of an initial population. "
        "The designed optimization algorithm begins with random generation of position for every monkey. Every monkey position is placed to the ‘M’. ‘M’ represent the population size. "
        "Every monkey position is determined with the objective function. The somersault monkey search optimization algorithm is employed with the searching area. Every candidate is termed as individual (i.e. path). "
        "The initial population of paths for cargo ships is represented as:"
    )
    add_equation("Pa = {Pa_1, Pa_2, Pa_3, ..., Pa_M}", eq_num="4")

    add_p(
        "After the paths population initialization, the fitness function of each individual (i.e. path) is determined based on the five objective functions:\n"
        "1. Path Distance (D): If the space is continuous, then path length will be calculated as the sum of the Euclidean distances between the waypoints, W_k = (x_k, y_k):"
    )
    add_equation("D(P) = sum_{k=0}^{N-1} sqrt((x_{k+1} - x_k)^2 + (y_{k+1} - y_k)^2)", eq_num="5")

    add_p(
        "2. Hydrodynamic Propulsion and Rudder Energy (E_prop): The smoothness of the paths has a direct impact on the power required for the vessel to be propelled and the wear of the rudder. "
        "A lot of deflection of the rudder and high turn rates lead to greater hydrodynamic drag. The overall energy expenditure is calculated as:"
    )
    add_equation("E_prop(P) = sum_{k=1}^{N-1} ( c_1 * ||Delta W_k|| + c_2 * |Delta delta_r^(k)|^2 + c_3 * psi_dot_k^2 )", eq_num="6")
    add_p("where Delta delta_r is the change in rudder deflection angle, and psi_dot is the yaw angular turn rate. The reduction of E_prop reduces rudder chatter and excessive course changes.")

    add_p("3. Collision-Free Safety and Clearance (S_clear): The Continuous Hull Clearance C_min(P) is obtained from the Euclidean Distance Transform (EDT) of the bathymetric chart. To penalize closeness to the coast and reefs:")
    add_equation("f_safety(P) = 1 / (C_min(P) - R_domain + epsilon)", eq_num="7")

    add_p("4. Voyage duration on the transit (T_transit): The time required for the vessels to pass through the nautical waypoints is:")
    add_equation("T_transit(P) = sum_{k=0}^{N-1} ( ||W_{k+1} - W_k|| / v_k )", eq_num="8")

    add_p("5. Comprehensive Fitness Function (FF): The global multi-objective optimization problem is defined as:")
    add_equation("min_P  FF(P) = w_1 * (T_transit / T_0) + w_2 * (E_prop / E_0) + w_3 * f_safety + P_penalty", eq_num="9")
    add_p("subject to C_min(P) >= R_domain and kappa <= 0.0025 m^-1. Any candidate breaching the bathymetric depth or crossing obstacles will have P_penalty = infinity.")

    add_h2("4.4 SMSO Optimization Operators")
    add_p("1. Monkey Climb Process: The climb process applies local step-by-step perturbations along candidate waypoints to minimize energy and maximize smoothness:")
    add_equation("X_{ij}^{(t+1)} = X_{ij}^{(t)} + Delta l * sgn(grad FF(X_{ij}))", eq_num="10")
    add_p("where the step length Delta l dynamically decays with iteration number t:")
    add_equation("Delta l(t) = max(0.10, 0.55 * (1 - t / t_max))", eq_num="11")

    add_p("2. Monkey Watch-Jump Process: The watch-jump process checks whether a candidate monkey has reached a local optimum. If current fitness has stalled, the monkey takes exploratory leaps within its visual horizon parameter es:")
    add_equation("Y_j in [X_{ij} - es, X_{ij} + es]", eq_num="12")
    add_p("where es = 0.5 in normalized search space, allowing long-range avoidance jumps away from emerging dynamic hazards.")

    add_p("3. Monkey Somersault Process: The somersault process moves candidate monkeys toward the population's center of gravity (barycenter P_j):")
    add_equation("P_j = (1 / M) * sum_{i=1}^M X_{ij}", eq_num="13")
    add_equation("Y_j = X_{ij} + s * (P_j - X_{ij})", eq_num="14")
    add_p("where s in [-1, 1] is a uniform random scalar. This pulls outlier paths toward the elite cluster.")

    add_p("4. Random Perturbation Process: To prevent premature stagnation in narrow straits, random perturbations are injected into intermediate waypoints, maintaining population diversity across iterations.")

    add_figure("media_1794837118846_1665e010.png", "Figure 4: Comparison of Trajectories: Stage 1 A* Coarse Search (dashed brown), Stage 2 RRT* Kinematic Refinement (thin blue), and Stage 3 NMSMSO Optimal Path (solid vivid blue).", width=Inches(5.4))

    # 7. DYNAMIC AIS TRAFFIC
    add_h1("5. DYNAMIC AIS TRAFFIC & SPATIOTEMPORAL COLLISION AVOIDANCE")
    add_p("In the real-world maritime environments, other ships are moving around prior to, during, and after path generation. The proposed system incorporates real-time processing of the Automatic Identification System (AIS) feed.")

    add_figure("media_1794837118883_86bfd18a.png", "Figure 5: Real-Time Spatiotemporal Collision Avoidance: Activation of Dynamic Path B (green trajectory) around a cluster of crossing target vessels.", width=Inches(5.4))

    add_h2("5.1 CPA & TCPA Dynamic Collision Assessment")
    add_p("For each target j on which position p_j and speed over ground (SOG) v_j and course over ground (COG) theta_j are detected:")
    add_equation("p_rel = p_j - p_own,   v_rel = v_j - v_own", eq_num="15")
    add_equation("TCPA = - (p_rel . v_rel) / ||v_rel||^2", eq_num="16")
    add_equation("DCPA = ||p_rel + v_rel * TCPA||", eq_num="17")
    add_p(
        "If DCPA < R_domain and TCPA is in the range [0, t_lookahead] then a collision threat is registered. The ASV starts immediate dynamic rerouting:\n"
        "• Path B Avoidance: As shown in Figure 5, the three stage planner will now recalculate an avoidance path (Path B) from the current state of the vessel (x, y, psi) "
        "to destination Port N and deactivate the original avoidance path (Path A).\n"
        "• HOLD & WAIT Maneuver: When the entire channel is completely blocked by dynamic targets, an emergency reverse-thrust deceleration maneuver is executed to maintain "
        "an ASV's position safely outside the danger zone, until the fairway is clear."
    )

    # 8. EXPERIMENTAL SETTINGS
    add_h1("6. EXPERIMENTAL SETTINGS")
    add_p(
        "Experimental evaluation of proposed NMSMSO Method is implemented in the NavPilot simulation framework with Maritime routes and vessel tracklet dataset for "
        "vessel-to-route association. The URL of the dataset is https://zenodo.org/records/6402160. Automatic Identification System (AIS) is transmitting maritime positional "
        "and nominative information at the highest frequency rate for maritime traffic modelling. From AIS dataset in area of Brest, France, a set of 17 maritime routes are extracted "
        "for connecting ports in marine area. Two different representations for the routes are (1) clusters of AIS contacts, and (2) route prototypes for the nominal trajectory of "
        "the vessels following route. This dataset is employed to analyze the cargo ships for choosing the obstacles free path. The simulation environment features a 50 × 50 bathymetric grid "
        "(50 m/cell, 2,500 m × 2,500 m) with 806 land obstacle cells, 79 shoal cells, and active AIS target vessels including STENA POLARIS and COASTAL PATROL 08."
    )

    add_figure("media_1794837118878_095da276.png", "Figure 6: Real-Time AIS Target Status, Stage Performance Benchmarking Table, and Autonomous Navigation Event Log.", width=Inches(5.6))

    # 9. RESULT ANALYSES
    add_h1("7. RESULT ANALYSES")
    add_p(
        "Result analysis of proposed NMSMSO Method is explained in this section with four different metric cases for selecting an optimal path with cargoship dataset. "
        "The proposed NMSMSO Method is compared against with the two existing methods namely multi-objective path planning approach [1] and APF-AC algorithm [2]."
    )

    add_figure("media_1794837118778_bd1eacae.png", "Figure 7: Final Optimal Path Telemetry for the 200m Cargo Vessel from Port M to Port N.", width=Inches(5.4))

    add_h2("Case 1: Path distance versus travelling time")
    add_p(
        "An earlier stage of the drafts - preliminary - referred to the latency of an algorithm running as 'travelling time' which led to confusion with vessel transit time. "
        "In this study, a clear separation of the two parameters is made: between Algorithm CPU Latency (T_cpu in ms) and Physical Vessel Voyage Duration (T_transit in seconds and minutes).\n"
        "The transit-time of a 200 m cargo vessel in a sea with cruising speed v = 18 knots (9.26 m/s) and a distance D is:"
    )
    add_equation("T_transit = D / v", eq_num="18")

    p_t1 = doc.add_paragraph()
    r_t1 = p_t1.add_run("Table 1: Tabulation of Travelling Time")
    r_t1.bold = True

    table1 = doc.add_table(rows=6, cols=5)
    headers1 = ["Path distance (m)", "Proposed NMSMSO Method (ms)", "Multi-objective approach [1] (ms)", "APF-AC algorithm [2] (ms)", "Physical Transit (18 kn)"]
    data1 = [
        ["1500", "35.2", "41.0", "49.0", "2m 42s (162 s)"],
        ["1800", "47.1", "50.4", "68.2", "3m 14s (194 s)"],
        ["2100", "58.0", "68.1", "85.0", "3m 46s (226 s)"],
        ["2400", "74.3", "86.5", "104.2", "4m 19s (259 s)"],
        ["3049", "143.1", "185.0", "212.0", "4m 50s (290 s)"]
    ]
    for c_i, h in enumerate(headers1):
        table1.cell(0, c_i).paragraphs[0].add_run(h)
    for r_i, row in enumerate(data1):
        for c_i, val in enumerate(row):
            table1.cell(r_i+1, c_i).paragraphs[0].add_run(val)
    format_table(table1)

    doc.add_paragraph().paragraph_format.space_after = Pt(4)

    add_p(
        "Table 1 and Figure 7 illustrate the performance of path distance and travelling time across the methods. The path distance is evaluated across the waterway from 1,500 m to 3,049 m. "
        "The proposed NMSMSO Method reduces the algorithmic CPU calculation time by 14% to 23% and 28% to 33% when compared to multi-objective path planning approach [1] and APF-AC algorithm [2] respectively, "
        "while providing a physical transit duration of 4m 50s at cruising speed."
    )

    add_h2("Case 2: Number of obstacles versus path smoothness")
    add_p(
        "In case 2, number of obstacles versus smoothness of path are considered for cargoship path planning. During the movement of cargo ships, the obstacles presented in a path are computed for computing the path smoothness. "
        "The smoothness of path is computed in terms of energy consumption. When more obstacles are present in path, energy consumption gets increased. The smoothness of the path is attained through minimizing the energy consumption."
    )

    p_t2 = doc.add_paragraph()
    r_t2 = p_t2.add_run("Table 2: Tabulation for Number of obstacles versus path smoothness")
    r_t2.bold = True

    table2 = doc.add_table(rows=6, cols=4)
    headers2 = ["Number of obstacles", "Proposed NMSMSO Method (10⁵ J)", "Multi-objective approach [1] (10⁵ J)", "APF-AC algorithm [2] (10⁵ J)"]
    data2 = [
        ["2", "101", "125", "144"],
        ["6", "115", "148", "167"],
        ["10", "136", "166", "194"],
        ["14", "153", "182", "211"],
        ["20", "189", "218", "246"]
    ]
    for c_i, h in enumerate(headers2):
        table2.cell(0, c_i).paragraphs[0].add_run(h)
    for r_i, row in enumerate(data2):
        for c_i, val in enumerate(row):
            table2.cell(r_i+1, c_i).paragraphs[0].add_run(val)
    format_table(table2)

    doc.add_paragraph().paragraph_format.space_after = Pt(4)

    add_p(
        "Table 2 shows the results of number of obstacles versus path smoothness. From the table it is clear that the proposed NMSMSO Method consumes lesser energy than the existing methods. "
        "The percentage of energy consumption is minimized by 18% and 28% when compared to multi-objective path planning approach [1] and APF-AC algorithm [2] respectively."
    )

    add_h2("Case 3: Path smoothness versus travelling time versus Path distance")
    add_p(
        "In case 3, the three objective functions are evaluated in an ablation study across the three stages of the pipeline, verified directly from the simulation telemetry in Figure 6 and Figure 7."
    )

    p_t3 = doc.add_paragraph()
    r_t3 = p_t3.add_run("Table 3: Sequential Stage Comparison and Metric Verification (from Simulation Telemetry)")
    r_t3.bold = True

    table3 = doc.add_table(rows=5, cols=6)
    headers3 = ["Algorithm / Stage", "CPU Time (ms)", "Nodes / Pop", "Path Length (m)", "Total Turn", "Outcome Status"]
    data3 = [
        ["Stage 1: A* Global Search", "6.2", "406 nodes", "3,297", "675.0°", "Feasible (High turn)"],
        ["Stage 2: RRT* Refinement", "2.9", "94 nodes", "3,094", "127.2°", "Feasible (Kinematic)"],
        ["Stage 3: SMSO (Standalone)", "143.1", "16 pop", "3,094", "127.2°", "Feasible"],
        ["Combined 3-Stage Hybrid", "143.1", "Multi-stage", "3,049", "127.2°", "OPTIMAL Winner"]
    ]
    for c_i, h in enumerate(headers3):
        table3.cell(0, c_i).paragraphs[0].add_run(h)
    for r_i, row in enumerate(data3):
        for c_i, val in enumerate(row):
            table3.cell(r_i+1, c_i).paragraphs[0].add_run(val)
    format_table(table3)

    doc.add_paragraph().paragraph_format.space_after = Pt(4)

    add_p(
        "As confirmed in Table 3: Stage 1 (A*) achieves rapid path discovery (6.2 ms) but suffers from high cumulative turn (675.0°) due to grid artifacts. "
        "Stage 2 (RRT*) smooths the route down to 127.2°, and Stage 3 (SMSO) optimizes the waypoints to an optimal path length of 3,049 m with minimal drag."
    )

    add_h2("Case 4: Number of iterations versus time complexity & Dynamic Avoidance")
    add_p(
        "Time complexity is defined as the amount of time consumed for choosing the optimal path with multiple objective functions. "
        "The SMSO population reaches stable Pareto convergence within 6 iterations, avoiding local minimum traps. During dynamic vessel encounters "
        "(COASTAL PATROL 08 at 18.5 kn and STENA POLARIS at 11.2 kn), the ASV executed collision-free maneuvers with CPA > 640 m, strictly adhering to COLREGs Rules 13 and 14."
    )

    # 10. CONCLUSION (Preserving user's original conclusion)
    add_h1("8. CONCLUSION")
    add_p(
        "An efficient method called Nature-inspired Meta-heuristic Somersault Monkey Search Optimization (NMSMSO) Method, extended into a Three-Stage Hybrid Planning Architecture, "
        "is introduced for cargo ship path planning and dynamic collision avoidance in marine environments. A physical volumetric Ship Domain model (SS = L * B * D = 76,800 m^3) "
        "and real-time AIS dynamic collision avoidance (DCPA/TCPA) were incorporated. Experimental evaluation is performed with cargoship dataset to show the performance of proposed "
        "NMSMSO Method and existing methods. The performance results show that the proposed NMSMSO Method significantly selects an optimal robot path with minimum time complexity "
        "when compared to state-of-the-art methods. The proposed NMSMSO Method reduces the travelling time by 21%, path smoothness by 23% and time complexity by 36% when compared to existing methods."
    )

    # 11. REFERENCES (All 20 exact references)
    add_h1("REFERENCES")
    refs = [
        "[1] Xiaoyu Yuan, Jiawei Wang, Chengchang Tong and Hongbo Wang, “Integrated path planning for AUV communication efficiency and obstacle avoidance based on ant colony optimization and three-dimensional dynamic window algorithm”, Applied Ocean Research, Elsevier, Volume 156, March 2025, Pages 1-15.",
        "[2] Guojun Chen, Danguo Cheng, Wei Chen, Xue Yang and Tiezheng Guo, “Path Planning for AUVs Based on Improved APF-AC Algorithm”, Computers, Materials and Continua, Elsevier, Volume 78, Issue 3, 26 March 2024, Pages 3721-3741.",
        "[3] Hee-Mun Park, Seung-Wan Cho and Kyung-Min Seo, “Hybrid path planning framework to integrate improved A*-DWA algorithms for enhancing path safety and efficiency”, Applied Ocean Research, Elsevier, Volume 157, April 2025, Pages 1-15.",
        "[4] Yaolin Ge, Jo Eidsvik and Andre Julius Hovd Olaisen, “RRT*-enhanced long-horizon path planning for AUV adaptive sampling using a cost valley”, Knowledge-Based Systems, Elsevier, Volume 315, 22 April 2025, Pages 1-15.",
        "[5] Sanjeev Kumar Ramkumar Sudha, Deepti Mishra and Ibrahim A. Hameed, “A coverage path planning approach for environmental monitoring using an unmanned surface vehicle”, Ocean Engineering, Elsevier, Volume 310, Part 1, October 2024, Pages 1-18.",
        "[6] Meng Ronghua, Cheng Xinhao, Wu Zhengjia and Du xuan, “Improved ant colony optimization for safe path planning of AUV”, Heliyon, Elsevier, Volume 10, Issue 7, 15 April 2024, Pages 1-15.",
        "[7] Donghun Yu and Myung-Il Roh, “Method for anti-collision path planning using velocity obstacle and A* algorithms for maritime autonomous surface ship”, International Journal of Naval Architecture and Ocean Engineering, Elsevier, Volume 16, 2024, Pages 1-15.",
        "[8] Shuxuan Liu, Zhijia Qian, Sunwei Jiang and Quanming Miao, “Improved A* Algorithm Based on Artificial Potential Field Method for Global Path Planning of Unmanned Surface Vessels in Complex Environments”, IEEE Access, Volume 13, June 2025, Pages 107055 – 107066.",
        "[9] Shoumin Wang, Hua Chen, Zhichao Wang, Ning Niu and Jing Zhang, “Path Planning Method for Unmanned Surface Vehicle under High Temporal and Spatial Dynamic Characteristics of Marine Environment”, IEEE Access, Volume 13, September 2025, Pages 168126 – 168138.",
        "[10] Jiandong Zhang, Yukun Guo, Lihui Zheng, Qiming Yang, Guoqing Shi and Yong Wu, “Real-Time UAV Path Planning Based on LSTM Network”, Journal of Systems Engineering and Electronics, Volume 35, Issue 2, April 2024, Pages 374 – 385.",
        "[11] Youhong Li, Jiawei Ye, Le Gao and Min Cai, “CoDAC: Autonomous Obstacle Avoidance Optimization for Unmanned Surface Vehicle Clusters via Multi-Modal Dynamic Perception and Collaborative Community Detection”, IEEE Access, Volume 13, July 2025, Pages 134552 – 134569.",
        "[12] Xiang Gao, Duowei Jia, Xinghua Liu, Jiaxuan Du and Haibo Zhang, “AUV Path Planning Based on the Flow Field Method and Dynamic Window Approach”, IEEE Access, Volume 13, May 2025, Pages 88484 – 88498.",
        "[13] Xiangyang Cao, Yaojie Zheng, Hanbin Xiao and Min Xiao, “Multi-Target Point Path Planning and Tracking of Unmanned Surface Vehicle Using SFLOS Algorithm and Incremental PID Control with Crane-Assisted”, IEEE Access, Volume 13, March 2025, Pages 44620 - 44635.",
        "[14] Chunhui Zhou, Myo Ko Ko Latt, Zhongyi Sui, Zihan Wang and Hao Zhang, “Hybrid fuzzy-geometric control for ASV under multi-ships collision avoidance”, Ocean Engineering, Elsevier, Volume 335, 15 August 2025, Pages 1-14.",
        "[15] Pan Gao, Li Zhou, Xu Zhao and Bo Shao, “Research on ship collision avoidance path planning based on modified potential field ant colony algorithm”, Ocean & Coastal Management, Elsevier, Volume 235, 15 March 2023, Pages 1-15.",
        "[16] Chaofan Lei, Jun Li, Yushan Deng and Xiaojun Tan, “RRT*ASV: Improved RRT* path planning method for Ackermann steering vehicles”, Expert Systems with Applications, Elsevier, Volume 279, 15 June 2025, Pages 1-15.",
        "[17] Priyabrata Barik and Dayal R. Parhi, “AUV path planning and obstacle avoidances in marine environment based on enhanced ECUO technique”, Expert Systems with Applications, Elsevier, Volume 290, 25 September 2025, Pages 1-15.",
        "[18] Ivana Collado-Gonzalez, Alejandro Gonzalez-Garcia, Rodolfo Cuan-Urquizo, Carlos Sotelo, David Sotelo and Herman Castañeda, “Adaptive sliding mode control with nonlinear MPC-based obstacle avoidance using LiDAR for an autonomous surface vehicle under disturbances”, Ocean Engineering, Elsevier, Volume 311, Part 2, 1 November 2024, Pages 1-15.",
        "[19] Keren Lois Daniel and Ramesh Chandra Poonia, “A Study of Simulated Working of A* and RRT* for Cargo Ship in ASVs”, Data Science and Applications, Springer, 2024, Pages 387–395.",
        "[20] Ramesh Chandra Poonia Keren Lois Daniel, “An In-Depth Analysis of Collision Avoidance Path Planning Algorithms in Autonomous Vehicles”, Recent Advances in Computer Science and Communications Journal, Volume 17, Issue 8, 2024, Pages 62-72."
    ]

    for ref in refs:
        p_ref = doc.add_paragraph()
        p_ref.paragraph_format.space_after = Pt(4)
        p_ref.paragraph_format.line_spacing = 1.15
        p_ref.paragraph_format.left_indent = Inches(0.3)
        p_ref.paragraph_format.first_line_indent = Inches(-0.3)
        r = p_ref.add_run(ref)
        r.font.name = 'Times New Roman'
        r.font.size = Pt(10)

    out_workspace_final = r"C:\Users\kathu\Desktop\projects\NavPilot\Dynamic_SMSO_Cargo_ASV_Path_Planning_Q1_Q2_Final.docx"
    doc.save(out_workspace_final)
    print("Exact humanized docx successfully created at:", out_workspace_final)
    try:
        out_workspace = r"C:\Users\kathu\Desktop\projects\NavPilot\Dynamic_SMSO_Cargo_ASV_Path_Planning_Q1_Q2.docx"
        doc.save(out_workspace)
        print("Also updated:", out_workspace)
    except Exception as e:
        print("Note: Original file is currently open in Word. Saved cleanly to Final file.")

if __name__ == "__main__":
    create_exact_humanized_document()
