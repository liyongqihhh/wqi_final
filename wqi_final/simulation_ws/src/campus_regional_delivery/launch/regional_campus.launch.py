"""One Gazebo/PX4 backend, central carrier plus three regional carriers."""
import os
from pathlib import Path
import tempfile
from urllib.parse import urlparse

from ament_index_python.packages import get_package_share_directory,get_package_prefix,PackageNotFoundError
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable, SetLaunchConfiguration,
                            Shutdown, TimerAction)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer,Node,SetParameter
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue
import xacro
import yaml


def gazebo_exited(event, context):
    """Fail closed on a server crash, without a second shutdown during Ctrl+C."""
    details = getattr(event.action, "process_details", {})
    if details.get("name", "").startswith("gzserver-") and not context.is_shutdown:
        return [Shutdown(reason="Regional Gazebo server exited")]
    return []


def rviz_environment(driver):
    """Allow GPU selection from the parent shell or local software fallbacks."""
    if driver == "hardware":
        return {}
    if driver == "softpipe":
        return {"GALLIUM_DRIVER":"softpipe","DRAW_USE_LLVM":"0"}
    if driver == "llvmpipe":
        return {"GALLIUM_DRIVER":"llvmpipe"}
    raise ValueError("rviz_render_driver must be hardware, softpipe or llvmpipe")


def prepare(context):
    from campus_regional_delivery.layout import RegionalLayout
    from campus_regional_delivery.fleet import (fleet_model,fleet_parameters,fleet_rviz,
        prepare_uav_model,NAVIGATION_COMPONENTS,select_fleet)
    from cooperative_delivery.relay_vehicle import second_vehicle_remappings
    def share(name):
        return Path(get_package_share_directory(name))
    def value(name):
        return LaunchConfiguration(name).perform(context)
    def enabled(name):
        return value(name).lower() in ("true","yes","1")
    from campus_regional_delivery.runtime_profile import (
        FAST_CHARGE_POWER_W, FAST_UAV_SPEED_MPS, FAST_UAV_ACCELERATION_MPS2,
        FAST_UGV_SPEED_MPS, FAST_UGV_BRAKING_MARGIN_M, FAST_UGV_BRAKING_MPS2,
        fast_profile, model_for_profile, world_for_profile, energy_for_profile)
    profile=value("execution_profile")
    fast=fast_profile(profile)
    middleware=value("rmw_implementation")
    try:
        get_package_prefix(middleware)
    except PackageNotFoundError as error:
        raise RuntimeError("ROS middleware is missing: "+middleware+
            ". For this scene install: sudo apt install ros-humble-rmw-cyclonedds-cpp") from error
    package = share("campus_regional_delivery")
    gate=Path(get_package_prefix("campus_regional_delivery"))/"lib/campus_regional_delivery/wait_for_regional_navigation"
    if not os.access(gate,os.X_OK):
        raise RuntimeError("Regional startup helper is not executable; check source script permissions and rebuild the workspace")
    import socket
    address=urlparse(context.environment.get("GAZEBO_MASTER_URI","http://localhost:11345"))
    try:
        connection=socket.create_connection((address.hostname or "localhost",address.port or 11345),timeout=.5)
    except OSError:
        pass
    else:
        connection.close()
        raise RuntimeError("The selected Gazebo master is occupied; stop the previous simulation first")
    layout = RegionalLayout(value("layout_file"))
    delivery_mode=value("delivery_mode")
    solo=delivery_mode=="uav_only"
    with_uav=enabled("uav") and delivery_mode!="ugv_only"
    if solo and not with_uav:
        raise ValueError("UAV-only delivery requires uav:=true")
    vehicles={} if solo else select_fleet(layout.vehicles,value("vehicle"),with_uav,enabled("start_mission_manager"))
    energy_enabled=enabled("enable_energy_constraints")
    dynamic_enabled=enabled("enable_dynamic_obstacles")
    density=value("obstacle_density")
    if density!="none" and not dynamic_enabled:
        raise ValueError("A traffic density requires enable_dynamic_obstacles:=true")
    if energy_enabled and not solo and len(vehicles)!=4:
        raise ValueError("Regional energy accounting requires all four vehicles")
    assets = package/"assets"
    visual_version = LaunchConfiguration("campus_visual_version", default="v2").perform(context)
    from campus_regional_delivery.campus_visuals import add_birds, campus_world, style_traffic
    source_world = campus_world(assets, visual_version)
    # Refuse stale generated assets instead of silently mixing coordinate sets.
    import hashlib,json
    manifest=json.loads((assets/"layout_validation.json").read_text())
    if hashlib.sha256(layout.path.read_bytes()).hexdigest() != manifest["layout_sha256"]:
        raise RuntimeError("Layout changed: regenerate regional assets before starting Gazebo")
    if with_uav:
        import socket
        for kind,port in ((socket.SOCK_STREAM,4560),(socket.SOCK_DGRAM,8888)):
            with socket.socket(socket.AF_INET,kind) as probe:
                if kind==socket.SOCK_STREAM:
                    probe.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
                try:
                    probe.bind(("0.0.0.0",port))
                except OSError as error:
                    raise RuntimeError("Stop the previous PX4 simulation before starting this scene") from error
    generated_root=Path(os.environ.get("WQI_BUILD_ROOT","/tmp"))/"generated_models"
    generated_root.mkdir(parents=True,exist_ok=True)
    generated=Path(tempfile.mkdtemp(prefix="regional_campus_",dir=generated_root))
    if visual_version == "v2" and dynamic_enabled and density != "none":
        source_world = add_birds(source_world, generated/"campus_with_birds.world")
    original=xacro.process_file(str(share("ugvcar_description")/"urdf/ugvcar/ugvcar.urdf.xacro"),
        mappings={"visualize_sensor_rays":value("visualize_sensor_rays")}).toxml()
    original_params=yaml.safe_load((share("ugvcar_navigation2")/"config/nav2_params.yaml").read_text())
    namespaces=[r["namespace"] for r in vehicles.values()]
    entities=[]
    for r in vehicles.values():
        ns=r["namespace"]
        description=model_for_profile(fleet_model(original,ns),profile)
        params=generated/f"{ns}_nav2.yaml"
        navigation_data=fleet_parameters(
            original_params,share("ugvcar_navigation2"),ns,namespaces,
            map_resolution=layout.resolution,dynamic=dynamic_enabled,execution_profile=profile)
        if dynamic_enabled:
            import xml.etree.ElementTree as ET
            bt=ET.parse(share("ugvcar_navigation2")/"behavior_trees/navigate_to_pose_dynamic_replanning.xml")
            for condition in bt.findall(".//DynamicObstacleChanged"):
                condition.set("status_topic",f"/{ns}/ugv/dynamic_replanning/status")
            for truncation in bt.findall(".//TruncatePathLocal"):
                truncation.set("robot_frame",f"{ns}/base_link")
            tree_file=generated/f"{ns}_dynamic_navigation.xml"
            bt.write(tree_file,encoding="unicode")
            navigation_data[ns]["bt_navigator"]["ros__parameters"]["default_nav_to_pose_bt_xml"]=str(tree_file)
        params.write_text(yaml.safe_dump(navigation_data))
        entities.append(Node(package="robot_state_publisher",executable="robot_state_publisher",namespace=ns,
            name="robot_state_publisher",parameters=[{"use_sim_time":True,
            "robot_description":ParameterValue(description,value_type=str)}],output="screen"))
    rviz=generated/"regional.rviz"
    if value("rviz_config"):
        rviz=Path(value("rviz_config"))
        if not rviz.is_file():
            raise ValueError("RViz configuration does not exist: "+str(rviz))
    else:
        view=fleet_rviz(yaml.safe_load((share("cooperative_delivery")/"rviz/cooperative.rviz").read_text()),vehicles,with_uav,energy_enabled and not solo,dynamic_enabled)
        if fast:
            view["Visualization Manager"]["Global Options"]["Frame Rate"]=5
            for display in view["Visualization Manager"]["Displays"]:
                if "Decay Time" in display:display["Decay Time"]=0
                if "Topic" in display:display["Topic"]["Depth"]=1
        rviz.write_text(yaml.safe_dump(view))
    def include(path,arguments):
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),launch_arguments=arguments.items())
    entities += [RegisterEventHandler(OnProcessExit(on_exit=gazebo_exited)),
        include(share("gazebo_ros")/"launch/gazebo.launch.py",
        {"world":str(world_for_profile(source_world,generated/"fast_visual.world",profile,int(value("fast_physics_rate")))),"gui":value("gui"),"verbose":"true","server_required":"false"})]
    energy_parameters={"use_sim_time":True,"energy_file":value("energy_file"),
        "uav_energy_file":value("uav_energy_file"),"ugv_energy_file":value("ugv_energy_file")}
    if fast:
        for key,setting,setting_value in (("ugv_energy_file","planning_speed_mps",.55),
                                         ("uav_energy_file","charge_power_w",FAST_CHARGE_POWER_W)):
            target=generated/(key+".yaml")
            target.write_text(yaml.safe_dump(energy_for_profile(
                yaml.safe_load(Path(energy_parameters[key]).read_text()),setting,setting_value)))
            energy_parameters[key]=str(target)
    if energy_enabled and not solo:
        entities.append(Node(package="campus_regional_delivery",executable="regional_energy_manager",
            namespace="regional_delivery",name="energy_manager",output="screen",
            parameters=[energy_parameters,{"with_uav":with_uav}]))
    shared=[]
    lifecycle=[]
    for name,topic,yaml_file in (("regional_map_server","/map","regional_map.yaml"),
        ("regional_global_mask","/global_keepout_filter_mask","regional_keepout.yaml"),
        ("regional_local_mask","/local_keepout_filter_mask","regional_keepout.yaml")):
        shared.append(Node(package="nav2_map_server",executable="map_server",name=name,output="screen",
            parameters=[{"use_sim_time":True,"yaml_filename":str(assets/yaml_file),"topic_name":topic}]))
        lifecycle.append(name)
    for kind in ("global","local"):
        name=f"regional_{kind}_filter_info"
        shared.append(Node(package="ugvcar_navigation2",executable="managed_filter_info_server",name=name,
            output="screen",parameters=[{"use_sim_time":True,"type":0,"base":0.,"multiplier":1.,
            "filter_info_topic":f"/{kind}_costmap_filter_info","mask_topic":f"/{kind}_keepout_filter_mask"}]))
        lifecycle.append(name)
    shared.append(Node(package="nav2_lifecycle_manager",executable="lifecycle_manager",name="regional_map_lifecycle",
        output="screen",parameters=[{"use_sim_time":True,"autostart":True,"node_names":lifecycle}]))
    entities += shared
    traffic_actions=[]
    if dynamic_enabled:
        from campus_regional_delivery.dynamic_scenario import traffic_config
        scenario_file=generated/"regional_obstacles.yaml"
        traffic = traffic_config(layout, ground_reference_speed=FAST_UGV_SPEED_MPS if fast else .40,
                                 motion_mode=value("obstacle_motion"))
        if visual_version == "v2":
            style_traffic(traffic, assets)
        scenario_file.write_text(yaml.safe_dump(traffic))
        # Random traffic starts on insertion; route mode retains encounter gates.
        traffic_actions.append(include(share("campus_dynamic_obstacles")/"launch/dynamic_obstacles.launch.py",
            {"config_file":str(scenario_file),"density":density,"random_seed":value("obstacle_seed")}))
    nav_stages=[]
    nodes=tuple((package,name) for name,(package,_) in NAVIGATION_COMPONENTS.items())
    for ns in namespaces:
        stage=[]
        components=[]
        stage.append(Node(package="campus_regional_delivery",executable="regional_localizer",namespace=ns,
            output="screen",parameters=[{"use_sim_time":True,
                "max_forward_speed":FAST_UGV_SPEED_MPS if fast else .40}]))
        if dynamic_enabled:
            prediction_remaps=[(a,"/"+ns+b[len("/ugv_b"):])
                               for a,b in second_vehicle_remappings(predictor=True)]
            stage.append(Node(package="ugvcar_navigation2",executable="dynamic_obstacle_predictor.py",
                name="dynamic_obstacle_predictor",namespace=ns,output="screen",remappings=prediction_remaps,
                parameters=[{"use_sim_time":True,"robot_radius":.60,
                    "safety_margin":FAST_UGV_BRAKING_MARGIN_M if fast else .30,
                    "braking_deceleration":FAST_UGV_BRAKING_MPS2 if fast else .60}]))
        for pkg,exe in nodes:
            remaps=[(a,"/"+ns+b[len("/ugv_b"):]) for a,b in second_vehicle_remappings()]
            if exe in ("controller_server","behavior_server"):
                remaps += [("cmd_vel","cmd_vel_nav")]
            if exe=="velocity_smoother":
                remaps += [("cmd_vel","cmd_vel_nav"),("cmd_vel_smoothed","cmd_vel")]
            params=[str(generated/f"{ns}_nav2.yaml"),{"use_sim_time":True,"bond_timeout":30.}]
            if enabled("use_composition"):
                components.append(ComposableNode(package=pkg,plugin=NAVIGATION_COMPONENTS[exe][1],
                    name=exe,namespace=ns,parameters=params,remappings=remaps))
            else:
                stage.append(Node(package=pkg,executable=exe,name=exe,namespace=ns,output="screen",
                    parameters=params,remappings=remaps))
        lifecycle_params={"use_sim_time":True,"autostart":True,"bond_timeout":30.,
            "node_names":[exe for _,exe in nodes]}
        if enabled("use_composition"):
            components.append(ComposableNode(package="nav2_lifecycle_manager",
                plugin="nav2_lifecycle_manager::LifecycleManager",name="lifecycle_manager_navigation",
                namespace=ns,parameters=[lifecycle_params]))
            # Unload components before stopping their ROS context.
            stage.append(ComposableNodeContainer(package="campus_regional_delivery",executable="regional_nav_container",
                name="nav2_container",namespace=ns,output="screen",
                arguments=["--vehicle-namespace",ns],sigterm_timeout="45.0",sigkill_timeout="10.0",
                parameters=[str(generated/f"{ns}_nav2.yaml"),{"use_sim_time":True}],
                composable_node_descriptions=components))
        else:
            stage.append(Node(package="nav2_lifecycle_manager",executable="lifecycle_manager",name="lifecycle_manager_navigation",
                namespace=ns,output="screen",parameters=[lifecycle_params]))
        waiter=Node(package="campus_regional_delivery",executable="wait_for_regional_navigation",
            name="wait_for_"+ns,output="screen",parameters=[{"use_sim_time":True,
            "vehicle_namespace":ns,"timeout_wall_s":240.}])
        nav_stages.append(stage+[waiter])
    extra=[Node(package="campus_regional_delivery",executable="regional_markers",output="screen",
        parameters=[{"use_sim_time":True,"layout_file":value("layout_file")}]),
        TimerAction(period=10.,actions=[Node(package="rviz2",executable="rviz2",name="regional_rviz",
        arguments=["-d",str(rviz)],parameters=[{"use_sim_time":True}],
        additional_env=rviz_environment(value("rviz_render_driver")),
        output="screen",condition=IfCondition(value("rviz")))])]
    if dynamic_enabled:
        extra.extend(traffic_actions)
        extra.append(Node(package="campus_regional_delivery",executable="regional_dynamic_monitor",
            namespace="regional_delivery",output="screen",parameters=[{"use_sim_time":True}]))
    aircraft_start=[]
    aircraft_inserted=[False]
    if with_uav:
        px4=Path(value("px4_autopilot_dir"))
        uav_sdf=generated/"regional_uav.sdf"
        prepare_uav_model(px4/"Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/iris/iris.sdf",
            px4/"build/px4_sitl_default/build_gazebo-classic/libgazebo_imu_plugin.so",share("uav_description"),
            namespaces,uav_sdf,enabled("visualize_sensor_rays"),execution_profile=profile)
        uav_xml=xacro.process_file(str(share("uav_description")/"urdf/uav.urdf.xacro"),mappings={
            "params_path":str(share("uav_description")/"config/uav_model.yaml"),"enable_docking":str(not solo).lower(),
            "visualize_sensor_rays":value("visualize_sensor_rays")}).toxml()
        hx,hy,hz,hyaw=layout.hub["uav_pad"]
        aircraft_spawn=Node(package="gazebo_ros",executable="spawn_entity.py",name="spawn_regional_uav",output="screen",
                arguments=["-entity","campus_uav","-file",str(uav_sdf),"-robot_namespace","/uav",
                "-timeout","180","-x",str(hx),"-y",str(hy),"-z",str(.03 if solo else hz),"-Y",str(hyaw)])
        control_arguments={
            "enable_energy_constraints":value("enable_energy_constraints"),
            "start_battery_manager":str(solo).lower(),
            "validate_dynamic_paths":str(dynamic_enabled).lower(),
            # Solo corridors pass between facades; keep the speed-dependent
            # braking envelope compatible with their planned clearance.
            "dynamic_setpoint_max_step":("1.5" if solo else "2.0") if fast else "0.8",
            "dynamic_path_lookahead":"2.2" if fast else "1.5",
            "dynamic_cruise_enabled":str(fast).lower(),
            "horizontal_speed_limit":str(FAST_UAV_SPEED_MPS if fast else 0.0),
            "horizontal_acceleration_limit":str(FAST_UAV_ACCELERATION_MPS2 if fast else 0.0),
            "enable_sim_velocity_aiding":str(not solo).lower(),"use_sim_time":"true"}
        if solo and energy_enabled:
            from campus_regional_delivery.energy_model import load_energy_configuration
            settings, _, _, _ = load_energy_configuration(
                *(energy_parameters[key] for key in ("energy_file","uav_energy_file","ugv_energy_file")))
            control_arguments["initial_battery_percentage"]=str(settings["uav_initial_soc"])
            control_arguments["battery_config"]=energy_parameters["uav_energy_file"]
        aircraft_start = [Node(package="robot_state_publisher",executable="robot_state_publisher",namespace="uav",
            name="robot_state_publisher",parameters=[{"use_sim_time":True,"frame_prefix":"uav/",
            "robot_description":ParameterValue(uav_xml,value_type=str)}]),
            Node(package="tf2_ros",executable="static_transform_publisher",name="uav_map_to_odom",
                arguments=["--frame-id","map","--child-frame-id","uav/odom"]),
            aircraft_spawn,
            include(share("uav_px4_bringup")/"launch/px4_sitl.launch.py",{
                "px4_autopilot_dir":str(px4),"moving_base":str(not solo).lower(),
                "horizontal_velocity_limit":str(FAST_UAV_SPEED_MPS if fast else 12.0),
                "enable_energy_constraints":value("enable_energy_constraints")}),
            include(share("uav_control")/"launch/uav_control.launch.py",control_arguments)]
    if solo and enabled("start_mission_manager"):
        from campus_regional_delivery.solo_flight import regional_waypoints
        defaults=yaml.safe_load((share("uav_navigation")/"config/uav_delivery_waypoints.yaml").read_text())["flight"]
        geometry=yaml.safe_load((assets/"building_geometry.yaml").read_text())
        waypoints=generated/"regional_uav_waypoints.yaml"
        waypoints.write_text(yaml.safe_dump(regional_waypoints(layout,geometry,defaults),allow_unicode=True))
        extra.append(Node(package="uav_application",executable="delivery_mission_manager",
            namespace="uav",output="screen",parameters=[{"use_sim_time":True,"waypoint_file":str(waypoints),
            "battery_config":energy_parameters["uav_energy_file"],"energy_constraints_enabled":energy_enabled}]))
    elif enabled("start_mission_manager") and (with_uav or delivery_mode=="ugv_only"):
        extra.append(Node(package="campus_regional_delivery",executable="regional_mission_manager",namespace="regional_delivery",
            name="mission_manager",output="screen",parameters=[{"use_sim_time":True,
            "layout_file":value("layout_file"),"delivery_mode":delivery_mode,
            "require_dynamic_traffic":dynamic_enabled,
            "pause_on_failed_test":dynamic_enabled and enabled("pause_on_failed_test"),
            "drive_stagnation_timeout_sim_s":float(value("drive_stagnation_timeout_sim_s")),
            "enable_energy_constraints":energy_enabled},energy_parameters]))
    spawns=[]
    for r in vehicles.values():
        ns=r["namespace"]
        x,y,z,yaw=r["depot_pose"]
        spawns.append(Node(package="gazebo_ros",executable="spawn_entity.py",name="spawn_"+ns,output="screen",
            arguments=["-topic",f"/{ns}/robot_description","-entity",ns,"-timeout","180",
                       "-x",str(x),"-y",str(y),"-z",str(z),"-Y",str(yaw)]))
    # Finish Gazebo sensor/model creation before bringing up the four Nav2 stacks.
    # Do not let a blocked model insertion starve already-active navigation bonds.
    if with_uav:
        def check_aircraft_insertion(_context):
            if not _context.is_shutdown and not aircraft_inserted[0]:
                return [Shutdown(reason="UAV insertion exceeded 240 wall seconds; inspect Gazebo/PX4 startup logs")]
            return []
        aircraft_start.append(TimerAction(period=240.,actions=[OpaqueFunction(function=check_aircraft_insertion)]))
        def aircraft_spawned(event,_context):
            if _context.is_shutdown:
                return []
            if event.returncode:
                return [Shutdown(reason="Regional UAV model insertion failed")]
            aircraft_inserted[0]=True
            return extra if solo else nav_stages[0]
        entities.append(RegisterEventHandler(OnProcessExit(target_action=aircraft_spawn,on_exit=aircraft_spawned)))
    for index,stage in enumerate(nav_stages):
        def navigation_ready(event,_context,index=index):
            if _context.is_shutdown:
                return []
            if event.returncode:
                return [Shutdown(reason=f"Regional navigation stage {index} did not activate")]
            return nav_stages[index+1] if index+1<len(nav_stages) else extra
        entities.append(RegisterEventHandler(OnProcessExit(target_action=stage[-1],on_exit=navigation_ready)))
    for i,spawn in enumerate(spawns):
        def spawned(event,_context,index=i):
            if _context.is_shutdown:
                return []
            if event.returncode:
                return [Shutdown(reason="Regional UGV spawn failed")]
            return [spawns[index+1]] if index+1<len(spawns) else (aircraft_start if with_uav else nav_stages[0])
        entities.append(RegisterEventHandler(OnProcessExit(target_action=spawn,on_exit=spawned)))
    if solo:
        entities.extend(aircraft_start)
    else:
        entities.append(spawns[0])
    return entities


def generate_launch_description():
    share=Path(get_package_share_directory("campus_regional_delivery"))
    px4=LaunchConfiguration("px4_autopilot_dir")
    return LaunchDescription([
        DeclareLaunchArgument("layout_file",default_value=str(share/"config/campus_regions.yaml")),
        DeclareLaunchArgument("gui",default_value="true"),DeclareLaunchArgument("rviz",default_value="true"),
        DeclareLaunchArgument("execution_profile",default_value="stable",choices=["stable","fast_test"]),
        DeclareLaunchArgument("campus_visual_version",default_value="v2",choices=["original","v2"]),
        DeclareLaunchArgument("fast_physics_rate",default_value="250",choices=["250","500"]),
        DeclareLaunchArgument("rviz_render_driver",default_value="softpipe",choices=["hardware","softpipe","llvmpipe"]),
        DeclareLaunchArgument("rviz_config",default_value=""),
        DeclareLaunchArgument("vehicle",default_value="all",choices=["all","ugv_00","ugv_01","ugv_02","ugv_03"]),
        DeclareLaunchArgument("start_mission_manager",default_value="true"),
        DeclareLaunchArgument("uav",default_value="true"),
        DeclareLaunchArgument("delivery_mode",default_value="cooperative",choices=["cooperative","ugv_only","uav_only"]),
        DeclareLaunchArgument("enable_energy_constraints",default_value="false"),
        DeclareLaunchArgument("enable_dynamic_obstacles",default_value="false"),
        DeclareLaunchArgument("pause_on_failed_test",default_value="true"),
        DeclareLaunchArgument("drive_stagnation_timeout_sim_s",default_value="60.0"),
        DeclareLaunchArgument("obstacle_density",default_value="none",
            choices=["none","low","medium","high","very_high","extreme"]),
        DeclareLaunchArgument("obstacle_seed",default_value="42"),
        DeclareLaunchArgument("obstacle_motion",default_value="random",choices=["random","route"]),
        DeclareLaunchArgument("energy_file",default_value=str(share/"config/regional_energy.yaml")),
        DeclareLaunchArgument("uav_energy_file",default_value=str(Path(get_package_share_directory("uav_control"))/"config/battery_model.yaml")),
        DeclareLaunchArgument("ugv_energy_file",default_value=str(Path(get_package_share_directory("cooperative_delivery"))/"config/ugv_energy_model.yaml")),
        DeclareLaunchArgument("use_composition",default_value="true"),
        DeclareLaunchArgument("rmw_implementation",default_value=EnvironmentVariable(
            "RMW_IMPLEMENTATION",default_value="rmw_cyclonedds_cpp")),
        DeclareLaunchArgument("visualize_sensor_rays",default_value="false"),
        DeclareLaunchArgument("px4_autopilot_dir",default_value=EnvironmentVariable("PX4_AUTOPILOT_DIR",
            default_value="/home/wqi/design_final_artifacts/px4/PX4-Autopilot")),
        SetEnvironmentVariable("RMW_IMPLEMENTATION",LaunchConfiguration("rmw_implementation")),
        SetEnvironmentVariable("LP_NUM_THREADS",EnvironmentVariable("LP_NUM_THREADS",default_value="2")),
        SetEnvironmentVariable("GAZEBO_PLUGIN_PATH",[px4,"/build/px4_sitl_default/build_gazebo-classic:",
            EnvironmentVariable("GAZEBO_PLUGIN_PATH",default_value="")]),
        SetEnvironmentVariable("GAZEBO_MODEL_PATH",[str(share/"assets/meshes"),":",
            px4,"/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models:",
            EnvironmentVariable("GAZEBO_MODEL_PATH",default_value="")]),
        SetLaunchConfiguration("sigterm_timeout","20.0"),SetLaunchConfiguration("sigkill_timeout","10.0"),
        SetParameter(name="use_sim_time",value=True),SetParameter(name="bond_timeout",value=30.0),
        OpaqueFunction(function=prepare)])
