var force_feedback_forces = {
  state: {
    test_duration: 0.0,
    missing_property_warnings: {}
  },

  getprop_or_default: func(path, default_value) {
    var value = getprop(path);
    if(value != nil) {
      if(debug.isnan(value))
        return default_value;
      return value;
    }

    if(me.state.missing_property_warnings[path] == nil) {
      me.state.missing_property_warnings[path] = 1;
      logprint(LOG_INFO, "FG-haptic warning: missing property ", path,
               "; using a safe default");
    }
    return default_value;
  },

  update_pilot_g: func(path) {
    var pilot_path = path.getNode("pilot");
    if(pilot_path == nil) return;

    var pilot_x = me.getprop_or_default("/accelerations/pilot/x-accel-fps_sec", 0) / 32.174;
    var pilot_y = me.getprop_or_default("/accelerations/pilot/y-accel-fps_sec", 0) / 32.174;
    var pilot_z = (me.getprop_or_default("/accelerations/pilot/z-accel-fps_sec", -32.174) +
                   32.174) / 32.174;

    var axis_x = pilot_path.getNode("x");
    if(axis_x != nil) axis_x.setValue(-pilot_y);
    var axis_y = pilot_path.getNode("y");
    if(axis_y != nil) axis_y.setValue(pilot_x);
    var axis_z = pilot_path.getNode("z");
    if(axis_z != nil) axis_z.setValue(pilot_z);
  },

  update_stick_forces: func(path, config) {
    var stick_force_path = path.getNode("stick-force");
    if(stick_force_path == nil) return;

    var airspeed = me.getprop_or_default("/velocities/airspeed-kt", 0);
    var AoA = me.getprop_or_default("/orientation/alpha-deg", 0)*0.01745329;
    var slip_angle = me.getprop_or_default("/orientation/side-slip-deg", 0)*0.01745329;
    var density = me.getprop_or_default("/environment/density-slugft3", 0);
    var g_force = me.getprop_or_default("/accelerations/pilot/z-accel-fps_sec", -32.174) +
                  32.174;
    var base_force = density * airspeed * airspeed;
    var slip_coeff = 1.0 - config.slip_gain *
                     math.clamp(1.0 - math.cos(slip_angle), 0.0, 1.0);

    var aileron_base_force = base_force * config.aileron_gain;
    var elevator_base_force = base_force * config.elevator_gain;
    var rudder_base_force = base_force * config.rudder_gain;

    var stall_coeff = 0.0;
    if(config.stall_AoA > 0) {
      stall_coeff = AoA / config.stall_AoA;
      stall_coeff = stall_coeff * stall_coeff * stall_coeff * stall_coeff;
      stall_coeff = math.clamp(stall_coeff, 0.0, 1.0);
    }
    elevator_base_force = elevator_base_force * (1 - stall_coeff);
    aileron_base_force = aileron_base_force * (1 - stall_coeff);

    if(config.wing_shadow_enabled and
       config.wing_shadow_AoA and config.wing_shadow_angle and config.wing_shadow_depth != nil and
       AoA > config.wing_shadow_AoA and
       AoA < config.wing_shadow_AoA + config.wing_shadow_angle) {
      var shadow = (AoA - config.wing_shadow_AoA -
                   0.5 * config.wing_shadow_angle) /
                  (config.wing_shadow_angle * 0.5);
      shadow = math.clamp(shadow * shadow, 0.0, 1.0);
      var depth = math.clamp(config.wing_shadow_depth, 0.0, 1.0);
      shadow = (1.0 - depth) + shadow * depth;
      elevator_base_force = elevator_base_force * shadow;
    }

    var aileron_trim = me.getprop_or_default("/haptic/force-trim-aileron", 0);
    var elevator_trim = me.getprop_or_default("/haptic/force-trim-elevator", 0);
    var rudder_trim = me.getprop_or_default("/haptic/force-trim-rudder", 0);
    var aileron_angle =
      (me.getprop_or_default("/controls/flight/aileron", 0) + aileron_trim) *
      config.aileron_max_deflection;
    var elevator_angle =
      (me.getprop_or_default("/controls/flight/elevator", 0) + elevator_trim) *
      config.elevator_max_deflection;
    var rudder_angle =
      (me.getprop_or_default("/controls/flight/rudder", 0) + rudder_trim) *
      config.rudder_max_deflection;

    elevator_angle = elevator_angle + AoA;
    rudder_angle = rudder_angle - slip_angle;

    var aileron_force = aileron_base_force * math.sin(aileron_angle) * slip_coeff;
    var elevator_force = elevator_base_force * math.sin(elevator_angle) * slip_coeff;
    elevator_force = elevator_force + config.g_force_gain * g_force;
    var rudder_force = rudder_base_force * math.sin(rudder_angle);

    if(config.pusher_enabled and 
       config.pusher_start_AoA != nil and config.pusher_start_AoA > 0 and
       config.pusher_working_angle != nil and config.pusher_working_angle > 0.1 and
       AoA > config.pusher_start_AoA) {
      var pusher_add = (AoA - config.pusher_start_AoA) /
                       config.pusher_working_angle;
      pusher_add = math.clamp(pusher_add, 0.0, 1.0);
      elevator_force = elevator_force - pusher_add;
    }

    var axis_x = stick_force_path.getNode("aileron-alt", 1);
    if(axis_x != nil) axis_x.setValue(aileron_force);
    var axis_y = stick_force_path.getNode("elevator-alt", 1);
    if(axis_y != nil) axis_y.setValue(elevator_force);
    var axis_z = stick_force_path.getNode("rudder-alt", 1);
    if(axis_z != nil) axis_z.setValue(rudder_force);

    aileron_force = aileron_base_force * math.sin(config.aileron_max_deflection) *
                    slip_coeff;
    elevator_force = elevator_base_force * math.sin(config.elevator_max_deflection) *
                     slip_coeff;
    rudder_force = rudder_base_force * math.sin(config.rudder_max_deflection);

    axis_x = stick_force_path.getNode("aileron", 1);
    if(axis_x != nil) axis_x.setValue(aileron_force);
    axis_y = stick_force_path.getNode("elevator", 1);
    if(axis_y != nil) axis_y.setValue(elevator_force);
    axis_z = stick_force_path.getNode("rudder", 1);
    if(axis_z != nil) axis_z.setValue(rudder_force);

    axis_x = stick_force_path.getNode("trim-aileron", 1);
    if(axis_x != nil) axis_x.setValue(aileron_trim);
    axis_y = stick_force_path.getNode("trim-elevator", 1);
    if(axis_y != nil) axis_y.setValue(-elevator_trim);
    axis_z = stick_force_path.getNode("trim-rudder", 1);
    if(axis_z != nil) axis_z.setValue(rudder_trim);

    if(config.stick_shaker_enabled and
       AoA > config.stick_shaker_AoA and airspeed > config.stick_shaker_airspeed)
      setprop("/haptic/stick-shaker/trigger", 1);
    else
      setprop("/haptic/stick-shaker/trigger", 0);
  },

  update_ground_rumble: func(path) {
    var rumble_path = path.getNode("ground-rumble");
    if(rumble_path == nil) return;

    var period = 0.0;
    if(me.getprop_or_default("/gear/gear/wow", 0)) {
      var groundspeed = me.getprop_or_default("/velocities/groundspeed-kt", 0);
      if(groundspeed > 3.0)
        period = 40000.0 / groundspeed;
    }

    var period_node = rumble_path.getNode("period");
    if(period_node != nil) period_node.setValue(period);
  },

  run_test_mode: func(path, update_interval) {
    if(path == nil) return;

    var state = me.state;
    var stick_force_path = path.getNode("stick-force");
    var x = 0.0;
    var y = 0.0;
    var z = 0.0;
    var shaker = 0;

    if(state.test_duration < 10) {
      x = math.sin(3.14159*state.test_duration/5.0);
      y = math.cos(3.14159*state.test_duration/5.0);
      z = math.sin(3.14159*state.test_duration/5.0);
    } else if(state.test_duration < 16) {
      shaker = 1;
    } else {
      state.test_duration = 0.0;
    }

    if(stick_force_path != nil) {
      var axis_x = stick_force_path.getNode("aileron", 1);
      var axis_y = stick_force_path.getNode("elevator", 1);
      var axis_z = stick_force_path.getNode("rudder", 1);
      if(axis_x != nil) axis_x.setValue(x);
      if(axis_y != nil) axis_y.setValue(y);
      if(axis_z != nil) axis_z.setValue(z);
    }
    setprop("/haptic/stick-shaker/trigger", shaker);
    state.test_duration = state.test_duration + update_interval;
  },

  update: func(path, config, test_mode, update_interval) {
    if(test_mode) {
      me.run_test_mode(path, update_interval);
      return;
    }
    if(path == nil) return;

    me.update_pilot_g(path);
    me.update_stick_forces(path, config);
    me.update_ground_rumble(path);
  }
};
