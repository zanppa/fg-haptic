var force_feedback_config = {
  state: {
    aileron_max_deflection: 20.0*0.01745329,
    elevator_max_deflection: 20.0*0.01745329,
    rudder_max_deflection: 20.0*0.01745329,
    aileron_gain: 0.05,
    elevator_gain: 0.05,
    g_force_gain: 0.003,
    rudder_gain: 3.0,
    slip_gain: 1.0,
    stall_AoA: 22.0*0.01745329,
    pusher_enabled: 0,
    pusher_start_AoA: 900.0*0.01745329,
    pusher_working_angle: 900.0*0.01745329,
    wing_shadow_enabled: 0,
    wing_shadow_AoA: 900.0*0.01745329,
    wing_shadow_angle: 900.0*0.01745329,
    wing_shadow_depth: 0.5,
    stick_shaker_enabled: 0,
    stick_shaker_AoA: 17.0*0.01745329,
    stick_shaker_airspeed: 10.0
  },
  missing_property_warnings: {},

  getprop_or_default: func(path, default_value) {
    var value = getprop(path);
    if(value != nil) return value;

    if(me.missing_property_warnings[path] == nil) {
      me.missing_property_warnings[path] = 1;
      logprint(LOG_INFO, "FG-haptic warning: missing property ", path,
               "; using the configured default");
    }
    return default_value;
  },

  update_aircraft_setup: func {
    var state = me.state;
    state.aileron_max_deflection =
      me.getprop_or_default("/haptic/aircraft-setup/aileron-max-deflection-deg",
                            state.aileron_max_deflection / 0.01745329)*0.01745329;
    state.elevator_max_deflection =
      me.getprop_or_default("/haptic/aircraft-setup/elevator-max-deflection-deg",
                            state.elevator_max_deflection / 0.01745329)*0.01745329;
    state.rudder_max_deflection =
      me.getprop_or_default("/haptic/aircraft-setup/rudder-max-deflection-deg",
                            state.rudder_max_deflection / 0.01745329)*0.01745329;

    state.aileron_gain = me.getprop_or_default("/haptic/aircraft-setup/aileron-gain",
                                                state.aileron_gain);
    state.elevator_gain = me.getprop_or_default("/haptic/aircraft-setup/elevator-gain",
                                                 state.elevator_gain);
    state.rudder_gain = me.getprop_or_default("/haptic/aircraft-setup/rudder-gain",
                                               state.rudder_gain);
    state.g_force_gain = me.getprop_or_default("/haptic/aircraft-setup/g-force-gain",
                                                state.g_force_gain);
    state.slip_gain = me.getprop_or_default("/haptic/aircraft-setup/slip-gain",
                                             state.slip_gain);

    state.stall_AoA =
      me.getprop_or_default("/haptic/aircraft-setup/stall-AoA",
                            state.stall_AoA / 0.01745329)*0.01745329;

    state.pusher_enabled =
      me.getprop_or_default("/haptic/aircraft-setup/pusher-enabled", 0);
    state.pusher_start_AoA =
      me.getprop_or_default("/haptic/aircraft-setup/pusher-start-AoA",
                            state.pusher_start_AoA / 0.01745329)*0.01745329;
    state.pusher_working_angle =
      me.getprop_or_default("/haptic/aircraft-setup/pusher-working-angle-deg",
                            state.pusher_working_angle / 0.01745329)*0.01745329;

    state.wing_shadow_enabled =
      me.getprop_or_default("/haptic/aircraft-setup/wing-shadow-enabled", 0);
    state.wing_shadow_AoA =
      me.getprop_or_default("/haptic/aircraft-setup/wing-shadow-AoA",
                            state.wing_shadow_AoA / 0.01745329)*0.01745329;
    state.wing_shadow_angle =
      me.getprop_or_default("/haptic/aircraft-setup/wing-shadow-angle-deg",
                            state.wing_shadow_angle / 0.01745329)*0.01745329;
    state.wing_shadow_depth =
      me.getprop_or_default("/haptic/aircraft-setup/wing-shadow-depth", state.wing_shadow_depth);

    state.stick_shaker_enabled =
      me.getprop_or_default("/haptic/aircraft-setup/stick-shaker-enabled", 0);
    state.stick_shaker_AoA =
      me.getprop_or_default("/haptic/aircraft-setup/stick-shaker-AoA",
                            state.stick_shaker_AoA / 0.01745329)*0.01745329;
    state.stick_shaker_airspeed =
      me.getprop_or_default("/haptic/aircraft-setup/stick-shaker-airspeed",
                            state.stick_shaker_airspeed);
  },

  get_force_parameters: func {
    var state = me.state;
    return {
      aileron_max_deflection: state.aileron_max_deflection,
      elevator_max_deflection: state.elevator_max_deflection,
      rudder_max_deflection: state.rudder_max_deflection,
      aileron_gain: state.aileron_gain,
      elevator_gain: state.elevator_gain,
      g_force_gain: state.g_force_gain,
      rudder_gain: state.rudder_gain,
      slip_gain: state.slip_gain,
      stall_AoA: state.stall_AoA,
      pusher_enabled: state.pusher_enabled,
      pusher_start_AoA: state.pusher_start_AoA,
      pusher_working_angle: state.pusher_working_angle,
      wing_shadow_enabled: state.wing_shadow_enabled,
      wing_shadow_AoA: state.wing_shadow_AoA,
      wing_shadow_angle: state.wing_shadow_angle,
      wing_shadow_depth: state.wing_shadow_depth,
      stick_shaker_enabled: state.stick_shaker_enabled,
      stick_shaker_AoA: state.stick_shaker_AoA,
      stick_shaker_airspeed: state.stick_shaker_airspeed
    };
  },

  init_aircraft_setup: func {
    var state = me.state;
    props.globals.initNode("/haptic/aircraft-setup/aileron-max-deflection-deg",
                           state.aileron_max_deflection/0.01745329, "DOUBLE");
    props.globals.initNode("/haptic/aircraft-setup/elevator-max-deflection-deg",
                           state.elevator_max_deflection/0.01745329, "DOUBLE");
    props.globals.initNode("/haptic/aircraft-setup/rudder-max-deflection-deg",
                           state.rudder_max_deflection/0.01745329, "DOUBLE");

    props.globals.initNode("/haptic/aircraft-setup/aileron-gain", state.aileron_gain, "DOUBLE");
    props.globals.initNode("/haptic/aircraft-setup/elevator-gain", state.elevator_gain, "DOUBLE");
    props.globals.initNode("/haptic/aircraft-setup/rudder-gain", state.rudder_gain, "DOUBLE");
    props.globals.initNode("/haptic/aircraft-setup/g-force-gain", state.g_force_gain, "DOUBLE");
    props.globals.initNode("/haptic/aircraft-setup/slip-gain", state.slip_gain, "DOUBLE");

    props.globals.initNode("/haptic/aircraft-setup/stall-AoA",
                           state.stall_AoA/0.01745329, "DOUBLE");
    props.globals.initNode("/haptic/aircraft-setup/pusher-enabled", state.pusher_enabled, "BOOL");
    props.globals.initNode("/haptic/aircraft-setup/pusher-start-AoA",
                           state.pusher_start_AoA/0.01745329, "DOUBLE");
    props.globals.initNode("/haptic/aircraft-setup/pusher-working-angle-deg",
                           state.pusher_working_angle/0.01745329, "DOUBLE");
    props.globals.initNode("/haptic/aircraft-setup/wing-shadow-enabled", state.wing_shadow_enabled, "BOOL");
    props.globals.initNode("/haptic/aircraft-setup/wing-shadow-AoA",
                           state.wing_shadow_AoA/0.01745329, "DOUBLE");
    props.globals.initNode("/haptic/aircraft-setup/wing-shadow-angle-deg",
                           state.wing_shadow_angle/0.01745329, "DOUBLE");
    props.globals.initNode("/haptic/aircraft-setup/wing-shadow-depth", state.wing_shadow_depth, "DOUBLE");
    props.globals.initNode("/haptic/aircraft-setup/stick-shaker-enabled", state.stick_shaker_enabled, "BOOL");
    props.globals.initNode("/haptic/aircraft-setup/stick-shaker-AoA",
                           state.stick_shaker_AoA/0.01745329, "DOUBLE");
    props.globals.initNode("/haptic/aircraft-setup/stick-shaker-airspeed",
                           state.stick_shaker_airspeed, "DOUBLE");
  },

  save_config_default: func {
    var filename = getprop("/sim/fg-home") ~ "/Export/haptic-default.xml";
    if(io.write_properties(path: filename, prop: "/haptic") != nil) {
      gui.popupTip("Haptic default configuration saved succesfully");
    } else {
      gui.popupTip("Error while saving configuration");
    }
  },

  save_config_aircraft: func {
    var filename = getprop("/sim/fg-home") ~ "/Export/haptic-" ~
                   getprop("/sim/aircraft-id") ~ ".xml";
    if(io.write_properties(path: filename, prop: "/haptic") != nil) {
      gui.popupTip("Haptic aircraft configuration saved succesfully");
    } else {
      gui.popupTip("Error while saving configuration");
    }
  },

  load_config_file: func(filename = "default", notice = 1) {
    var value = nil;
    var haptic_node = props.globals.getNode("/haptic");
    var config_filename = getprop("/sim/fg-home") ~ "/Export/haptic-" ~ filename ~ ".xml";
    var config = io.read_properties(path: config_filename);
    if(config == nil) {
      if(notice == 1)
        gui.popupTip("Could not load force-feedback configuration: " ~ config_filename);
      return 0;
    }

    value = config.getValue("enable-force-trim-aileron");
    if(value != nil) haptic_node.setValue("enable-force-trim-aileron", value);
    value = config.getValue("enable-force-trim-elevator");
    if(value != nil) haptic_node.setValue("enable-force-trim-elevator", value);
    value = config.getValue("enable-force-trim-rudder");
    if(value != nil) haptic_node.setValue("enable-force-trim-rudder", value);

    var devices = haptic_node.getChildren("device");
    var old_devices = config.getChildren("device");
    forindex(var i; old_devices) {
      var index = nil;
      forindex(var j; devices) {
        if(devices[j].getNode("name").getValue() ==
           old_devices[i].getNode("name").getValue()) {
          index = j;
          break;
        }
      }
      if(index == nil) continue;

      value = old_devices[i].getValue("autocenter");
      if(value != nil) devices[j].setValue("autocenter", value);
      value = old_devices[i].getValue("gain");
      if(value != nil) devices[j].setValue("gain", value);
      value = old_devices[i].getValue("friction");
      if(value != nil) devices[j].setValue("friction", value);
      value = old_devices[i].getValue("damping");
      if(value != nil) devices[j].setValue("damping", value);
      value = old_devices[i].getValue("low-pass-filter");
      if(value != nil) devices[j].setValue("low-pass-filter", value);

      value = old_devices[i].getValue("pilot/gain");
      if(value != nil) devices[j].setValue("pilot/gain", value);
      value = old_devices[i].getValue("pilot/x");
      if(value != nil) devices[j].setValue("pilot/x", value);
      value = old_devices[i].getValue("pilot/y");
      if(value != nil) devices[j].setValue("pilot/y", value);
      value = old_devices[i].getValue("pilot/z");
      if(value != nil) devices[j].setValue("pilot/z", value);

      value = old_devices[i].getValue("stick-force/gain");
      if(value != nil) devices[j].setValue("stick-force/gain", value);
      value = old_devices[i].getValue("stick-force/mode");
      if(value != nil) devices[j].setValue("stick-force/mode", value);
      value = old_devices[i].getValue("stick-force/x");
      if(value != nil) devices[j].setValue("stick-force/x", value);
      value = old_devices[i].getValue("stick-force/y");
      if(value != nil) devices[j].setValue("stick-force/y", value);
      value = old_devices[i].getValue("stick-force/z");
      if(value != nil) devices[j].setValue("stick-force/z", value);

      value = old_devices[i].getValue("stick-shaker/gain");
      if(value != nil) devices[j].setValue("stick-shaker/gain", value);
      value = old_devices[i].getValue("stick-shaker/direction");
      if(value != nil) devices[j].setValue("stick-shaker/direction", value);
      value = old_devices[i].getValue("stick-shaker/period");
      if(value != nil) devices[j].setValue("stick-shaker/period", value);

      value = old_devices[i].getValue("ground-rumble/gain");
      if(value != nil) devices[j].setValue("ground-rumble/gain", value);
      value = old_devices[i].getValue("ground-rumble/mode");
      if(value != nil) devices[j].setValue("ground-rumble/mode", value);
    }

    var aircraft_setup = config.getNode("aircraft-setup");
    if(aircraft_setup != nil) {
      value = aircraft_setup.getValue("aileron-max-deflection-deg");
      if(value != nil) haptic_node.setValue("aircraft-setup/aileron-max-deflection-deg", value);
      value = aircraft_setup.getValue("elevator-max-deflection-deg");
      if(value != nil) haptic_node.setValue("aircraft-setup/elevator-max-deflection-deg", value);
      value = aircraft_setup.getValue("rudder-max-deflection-deg");
      if(value != nil) haptic_node.setValue("aircraft-setup/rudder-max-deflection-deg", value);

      value = aircraft_setup.getValue("aileron-gain");
      if(value != nil) haptic_node.setValue("aircraft-setup/aileron-gain", value);
      value = aircraft_setup.getValue("elevator-gain");
      if(value != nil) haptic_node.setValue("aircraft-setup/elevator-gain", value);
      value = aircraft_setup.getValue("rudder-gain");
      if(value != nil) haptic_node.setValue("aircraft-setup/rudder-gain", value);
      value = aircraft_setup.getValue("g-force-gain");
      if(value != nil) haptic_node.setValue("aircraft-setup/g-force-gain", value);
      value = aircraft_setup.getValue("slip-gain");
      if(value != nil) haptic_node.setValue("aircraft-setup/slip-gain", value);

      value = aircraft_setup.getValue("stall-AoA");
      if(value != nil) haptic_node.setValue("aircraft-setup/stall-AoA", value);
      value = aircraft_setup.getValue("pusher-enabled");
      if(value != nil) haptic_node.setValue("aircraft-setup/pusher-enabled", value);
      value = aircraft_setup.getValue("pusher-start-AoA");
      if(value != nil) haptic_node.setValue("aircraft-setup/pusher-start-AoA", value);
      value = aircraft_setup.getValue("pusher-working-angle-deg");
      if(value != nil) haptic_node.setValue("aircraft-setup/pusher-working-angle-deg", value);
      value = aircraft_setup.getValue("wing-shadow-enabled");
      if(value != nil) haptic_node.setValue("aircraft-setup/wing-shadow-enabled", value);
      value = aircraft_setup.getValue("wing-shadow-AoA");
      if(value != nil) haptic_node.setValue("aircraft-setup/wing-shadow-AoA", value);
      value = aircraft_setup.getValue("wing-shadow-depth");
      if(value != nil) haptic_node.setValue("aircraft-setup/wing-shadow-depth", value);
      value = aircraft_setup.getValue("wing-shadow-angle-deg");
      if(value != nil) haptic_node.setValue("aircraft-setup/wing-shadow-angle-deg", value);
      value = aircraft_setup.getValue("stick-shaker-enabled");
      if(value != nil) haptic_node.setValue("aircraft-setup/stick-shaker-enabled", value);
      value = aircraft_setup.getValue("stick-shaker-AoA");
      if(value != nil) haptic_node.setValue("aircraft-setup/stick-shaker-AoA", value);
      value = aircraft_setup.getValue("stick-shaker-airspeed");
      if(value != nil) haptic_node.setValue("aircraft-setup/stick-shaker-airspeed", value);

      me.update_aircraft_setup();
    }

    if(notice == 1)
      gui.popupTip("Force-feedback configuration loaded");
    return 1;
  },

  load_config_default: func(notice = 1) {
    return me.load_config_file("default", notice);
  },

  load_config_aircraft: func(notice = 1) {
    return me.load_config_file(getprop("/sim/aircraft-id"), notice);
  },

  load_config_all: func {
    var success = me.load_config_default(0);
    success = success + me.load_config_aircraft(0);
    if(success == 0)
      gui.popupTip("Force feedback configuration could not be loaded");
    else
      gui.popupTip("Force feedback configuration loaded!");
    return success;
  },

  load_config_after_reconf: func {
    if(getprop("/haptic/devices-reconfigured") < 1)
      return;

    setprop("/haptic/devices-reconfigured", 0);
    if(me.load_config_all() > 0)
      setprop("/haptic/reconfigure", 1);
  }
};
