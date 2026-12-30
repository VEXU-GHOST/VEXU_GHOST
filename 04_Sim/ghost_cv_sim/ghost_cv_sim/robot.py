"""SDF for the drivable robot, plus the boxes the browser view draws for it. No ROS imports."""
import math

LIFT_X, CARRIAGE_Z = -0.06, 0.12


def parts(cfg):
    """{link: [(centre, size, rgb, solid)]} in base_link coordinates, lift down."""
    front, back, width = cfg["front"], cfg["back"], cfg["width"]
    length, mid = front - back, (front + back) / 2
    grey, dark, red, metal = (0.62, 0.64, 0.68), (0.12, 0.12, 0.14), (0.85, 0.15, 0.2), (0.75, 0.76, 0.8)
    rail_y = cfg["track_width"] / 2 - 0.035
    chassis = [((mid, 0, 0.050), (length, 2 * rail_y, 0.055), grey, True),
               ((mid, width / 2 - 0.006, 0.065), (length, 0.012, 0.045), red, True),
               ((mid, -width / 2 + 0.006, 0.065), (length, 0.012, 0.045), red, True),
               ((back + 0.07, 0, 0.11), (0.11, 0.14, 0.06), dark, True),          # brain + battery
               ((LIFT_X, 0.11, 0.26), (0.025, 0.012, 0.36), metal, True),         # lift towers
               ((LIFT_X, -0.11, 0.26), (0.025, 0.012, 0.36), metal, True),
               ((cfg["camera"][0] - 0.016, cfg["camera"][1], cfg["camera"][2]), (0.025, 0.09, 0.025), dark, False),
               ((cfg["camera"][0] - 0.03, -0.13, 0.21), (0.012, 0.012, 0.27), metal, False)]
    reach, h = cfg["claw_reach"], cfg["claw_height"]
    arm_end = reach - 0.07
    carriage = [((LIFT_X, 0, CARRIAGE_Z), (0.035, 0.21, 0.05), dark, False),
                (((LIFT_X + arm_end) / 2, 0.075, CARRIAGE_Z), (arm_end - LIFT_X, 0.012, 0.025), metal, True),
                (((LIFT_X + arm_end) / 2, -0.075, CARRIAGE_Z), (arm_end - LIFT_X, 0.012, 0.025), metal, True),
                ((arm_end, 0, (CARRIAGE_Z + h) / 2), (0.015, 0.16, CARRIAGE_Z - h + 0.02), dark, False),
                ((reach - 0.02, 0.052, h), (0.09, 0.01, 0.022), red, False),      # claw fingers
                ((reach - 0.02, -0.052, h), (0.09, 0.01, 0.022), red, False)]
    return {"chassis": chassis, "carriage": carriage}


def _inertial(mass, sx, sy, sz, com=(0, 0, 0)):
    return ("<inertial><pose>%.4f %.4f %.4f 0 0 0</pose><mass>%.4f</mass><inertia><ixx>%.5f</ixx>"
            "<iyy>%.5f</iyy><izz>%.5f</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>"
            % (tuple(com) + (mass, mass * (sy * sy + sz * sz) / 12, mass * (sx * sx + sz * sz) / 12,
                             mass * (sx * sx + sy * sy) / 12)))


def _surface(mu):
    return ("<surface><friction><ode><mu>%.2f</mu><mu2>%.2f</mu2></ode></friction>"
            "<contact><ode><max_vel>0.8</max_vel><min_depth>0.001</min_depth></ode></contact></surface>"
            % (mu, mu))


def _boxes(rows):
    out = []
    for i, (c, s, rgb, solid) in enumerate(rows):
        geometry = "<geometry><box><size>%.4f %.4f %.4f</size></box></geometry>" % tuple(s)
        pose = "<pose>%.4f %.4f %.4f 0 0 0</pose>" % tuple(c)
        colour = "%.2f %.2f %.2f 1" % tuple(rgb)
        out.append('<visual name="v%d">%s%s<material><ambient>%s</ambient><diffuse>%s</diffuse></material></visual>'
                   % (i, pose, geometry, colour, colour))
        if solid:
            out.append('<collision name="c%d">%s%s%s</collision>' % (i, pose, geometry, _surface(0.5)))
    return "".join(out)


def robot_sdf(cfg, sockets, plugin_path):
    body = parts(cfg)
    r, half_track = cfg["wheel_radius"], cfg["track_width"] / 2
    x, y, yaw = cfg["start"]
    links = ['<link name="chassis">%s%s' % (_inertial(cfg["mass"] - 1.1, 0.38, 0.36, 0.12, (0.01, 0, 0.07)),
                                           _boxes(body["chassis"]))]
    # Omni wheels at the ends: they roll and slide freely, so they only hold the robot level.
    for i, cx in enumerate((cfg["front"] - 0.03, cfg["back"] + 0.025)):
        for j, cy in enumerate((half_track - 0.05, 0.05 - half_track)):
            links.append('<collision name="omni%d%d"><pose>%.4f %.4f 0.0155 0 0 0</pose><geometry><sphere>'
                         "<radius>0.015</radius></sphere></geometry>%s</collision>" % (i, j, cx, cy, _surface(0.0)))
    links.append("</link>")
    for name, side in (("left", half_track), ("right", -half_track)):
        wheel = "<geometry><cylinder><radius>%.4f</radius><length>0.025</length></cylinder></geometry>" % r
        links.append(
            '<link name="%s_wheel"><pose>0 %.4f %.4f %.6f 0 0</pose>%s<collision name="c">%s%s</collision>'
            '<visual name="v">%s<material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse>'
            "</material></visual></link>"
            % (name, side, r, -math.pi / 2, _inertial(0.25, 2 * r, 2 * r, 0.025), wheel, _surface(1.1), wheel))
        links.append('<joint name="%s_wheel_joint" type="revolute"><parent>chassis</parent><child>%s_wheel</child>'
                     "<axis><xyz expressed_in=\"__model__\">0 1 0</xyz></axis></joint>" % (name, name))
    links.append('<link name="carriage">%s%s</link>' % (
        _inertial(0.6, 0.3, 0.17, 0.05, (0.05, 0, CARRIAGE_Z)), _boxes(body["carriage"])))
    links.append('<joint name="lift_joint" type="prismatic"><parent>chassis</parent><child>carriage</child>'
                 '<axis><xyz expressed_in="__model__">0 0 1</xyz><limit><lower>0</lower><upper>%.3f</upper>'
                 "</limit><dynamics><damping>2.0</damping></dynamics></axis></joint>" % cfg["lift_travel"])
    cam = "%.6f %.6f %.6f %.6f %.6f %.6f" % tuple(cfg["camera"])
    # The camera hangs on the chassis link; its own mount boxes sit behind the lens.
    sensor = ('<sensor name="camera" type="camera"><pose>%s</pose><always_on>true</always_on>'
              "<update_rate>%d</update_rate><camera><horizontal_fov>%.4f</horizontal_fov>"
              "<image><width>640</width><height>480</height><format>R8G8B8</format></image>"
              "<clip><near>0.03</near><far>8</far></clip></camera>"
              '<plugin name="camera_plugin" filename="libgazebo_ros_camera.so"><ros><namespace>/cv_sim</namespace>'
              "</ros><camera_name>camera</camera_name><frame_name>cv_camera_link</frame_name></plugin></sensor>"
              % (cam, cfg["camera_fps"], cfg["camera_hfov"]))
    links[0] += sensor
    wheel_free = cfg["top_speed"] / r
    plugin = ('<plugin name="ghost_cv_robot" filename="%s"><wheel_radius>%.4f</wheel_radius>'
              "<track_width>%.4f</track_width><wheel_free_speed>%.3f</wheel_free_speed>"
              "<side_stall_torque>%.3f</side_stall_torque><lift_speed>%.3f</lift_speed>"
              "<lift_force>%.1f</lift_force><lift_travel>%.3f</lift_travel>"
              "<claw_offset>%.4f 0 %.4f</claw_offset><camera_pose>%s</camera_pose>%s</plugin>"
              % (plugin_path, r, cfg["track_width"], wheel_free * 1.02, cfg["side_stall_torque"],
                 cfg["lift_speed"], cfg["lift_force"], cfg["lift_travel"], cfg["claw_reach"],
                 cfg["claw_height"], cam,
                 "".join("<socket>%.4f %.4f %.4f</socket>" % tuple(s) for s in sockets)))
    return ('<model name="robot"><pose>%.4f %.4f 0.001 0 0 %.4f</pose>%s%s</model>'
            % (x, y, yaw, "".join(links), plugin))
