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
  aircraft_setup_properties: [
    "aileron-max-deflection-deg",
    "elevator-max-deflection-deg",
    "rudder-max-deflection-deg",
    "aileron-gain",
    "elevator-gain",
    "rudder-gain",
    "g-force-gain",
    "slip-gain",
    "stall-AoA",
    "pusher-enabled",
    "pusher-start-AoA",
    "pusher-working-angle-deg",
    "wing-shadow-enabled",
    "wing-shadow-AoA",
    "wing-shadow-angle-deg",
    "wing-shadow-depth",
    "stick-shaker-enabled",
    "stick-shaker-AoA",
    "stick-shaker-airspeed"
  ],
  device_configuration_properties: [
    "autocenter",
    "gain",
    "friction",
    "damping",
    "low-pass-filter",
    "pilot/gain",
    "pilot/x",
    "pilot/y",
    "pilot/z",
    "stick-force/gain",
    "stick-force/mode",
    "stick-force/x",
    "stick-force/y",
    "stick-force/z",
    "stick-shaker/gain",
    "stick-shaker/direction",
    "stick-shaker/period",
    "ground-rumble/gain",
    "ground-rumble/mode"
  ],
  device_global_properties: [
    "enable-force-trim-aileron",
    "enable-force-trim-elevator",
    "enable-force-trim-rudder"
  ],
  storage_path: nil,

  set_storage_path: func(path) {
    me.storage_path = path;
  },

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

  get_device_configurations: func {
    return props.globals.getNode("/haptic/device-configurations", 1);
  },

  find_device_configuration: func(configurations, name) {
    var configured_devices = configurations.getChildren("device");
    forindex(var i; configured_devices) {
      if(configured_devices[i].getValue("name") == name)
        return configured_devices[i];
    }
    return nil;
  },

  copy_device_configuration: func(source, destination) {
    foreach(var property; me.device_configuration_properties) {
      var value = source.getValue(property);
      if(value != nil) destination.setValue(property, value);
    }
  },

  copy_device_global_properties: func(source, destination) {
    foreach(var property; me.device_global_properties) {
      var value = source.getValue(property);
      if(value != nil) destination.setValue(property, value);
    }
  },

  merge_connected_device_configurations: func {
    var haptic_node = props.globals.getNode("/haptic", 1);
    var configurations = me.get_device_configurations();
    var devices = haptic_node.getChildren("device");

    me.copy_device_global_properties(haptic_node, configurations);
    forindex(var i; devices) {
      var name_node = devices[i].getNode("name");
      if(name_node == nil) continue;
      var name = name_node.getValue();
      if(name == nil or name == "") continue;

      var configuration = me.find_device_configuration(configurations, name);
      if(configuration == nil) {
        configuration = configurations.addChild("device");
        configuration.setValue("name", name);
      }
      me.copy_device_configuration(devices[i], configuration);
    }
  },

  apply_device_configurations: func {
    var haptic_node = props.globals.getNode("/haptic", 1);
    var configurations = me.get_device_configurations();
    var devices = haptic_node.getChildren("device");

    me.copy_device_global_properties(configurations, haptic_node);
    forindex(var i; devices) {
      var name_node = devices[i].getNode("name");
      if(name_node == nil) continue;
      var name = name_node.getValue();
      if(name == nil or name == "") continue;

      var configuration = me.find_device_configuration(configurations, name);
      if(configuration != nil)
        me.copy_device_configuration(configuration, devices[i]);
    }
  },

  save_config_default: func {
    if (me.storage_path == nil) {
      gui.popupTip("Addon storage path is not available");
      return;
    }

    var filename = me.storage_path ~ "/haptic-aircraft.xml";
    if(io.write_properties(path: filename, prop: "/haptic/aircraft-setup") != nil) {
      gui.popupTip("Default aircraft configuration saved successfully");
    } else {
      gui.popupTip("Error while saving configuration");
    }
  },

  save_config_aircraft: func {
    var aircraft_id = getprop("/sim/aircraft-id");
    if(aircraft_id == nil or aircraft_id == "") {
      gui.popupTip("Cannot save aircraft configuration: aircraft id is unavailable");
      return;
    }
    if (me.storage_path == nil) {
      gui.popupTip("Addon storage path is not available");
      return;
    }
    var filename = me.storage_path ~ "/haptic-" ~ aircraft_id ~ ".xml";
    if(io.write_properties(path: filename, prop: "/haptic/aircraft-setup") != nil) {
      gui.popupTip("Aircraft configuration saved successfully");
    } else {
      gui.popupTip("Error while saving configuration");
    }
  },

  save_config_devices: func {
    me.merge_connected_device_configurations();

    if (me.storage_path == nil) {
      gui.popupTip("Addon storage path is not available");
      return;
    }

    var filename = me.storage_path ~ "/haptic-devices.xml";
    if(io.write_properties(path: filename, prop: "/haptic/device-configurations") != nil) {
      gui.popupTip("Haptic device configuration saved successfully");
    } else {
      gui.popupTip("Error while saving device configuration");
    }
  },

  load_aircraft_setup_file: func(filename, notice = 1) {
    if (me.storage_path == nil) {
      gui.popupTip("Addon storage path is not available");
      return;
    }
    var config_filename = me.storage_path ~ "/haptic-" ~ filename ~ ".xml";
    var config = io.read_properties(path: config_filename);
    if(config == nil) {
      if(notice == 1)
        gui.popupTip("Could not load force-feedback configuration: " ~ config_filename);
      return 0;
    }

    var aircraft_setup = config.getNode("aircraft-setup");
    if(aircraft_setup == nil) aircraft_setup = config;
    var haptic_node = props.globals.getNode("/haptic", 1);
    foreach(var property; me.aircraft_setup_properties) {
      var value = aircraft_setup.getValue(property);
      if(value != nil) haptic_node.setValue("aircraft-setup/" ~ property, value);
    }
    me.update_aircraft_setup();
    if(notice == 1)
      gui.popupTip("Aircraft configuration loaded");
    return 1;
  },

  load_config_file: func(filename = "aircraft", notice = 1) {
    return me.load_aircraft_setup_file(filename, notice);
  },

  load_config_default: func(notice = 1) {
    var loaded = me.load_aircraft_setup_file("aircraft", 0);
    if(loaded == 0)
      loaded = me.load_aircraft_setup_file("default", 0);
    if(notice == 1) {
      if(loaded > 0)
        gui.popupTip("Default aircraft configuration loaded");
      else
        gui.popupTip("No default aircraft configuration could be loaded");
    }
    return loaded;
  },

  load_config_aircraft: func(notice = 1) {
    var loaded = me.load_config_default(0);
    var aircraft_id = getprop("/sim/aircraft-id");
    if(aircraft_id != nil and aircraft_id != "" and aircraft_id != "aircraft")
      loaded = loaded + me.load_aircraft_setup_file(aircraft_id, 0);
    if(notice == 1) {
      if(loaded > 0)
        gui.popupTip("Aircraft configuration loaded");
      else
        gui.popupTip("No aircraft configuration could be loaded");
    }
    return loaded;
  },

  load_config_devices: func(notice = 1) {
    if (me.storage_path == nil) {
      gui.popupTip("Addon storage path is not available");
      return;
    }
    var config_filename = me.storage_path ~ "/haptic-devices.xml";
    var config = io.read_properties(path: config_filename);
    if(config == nil) {
      if(notice == 1)
        gui.popupTip("Could not load haptic device configuration: " ~ config_filename);
      return 0;
    }

    var configurations = me.get_device_configurations();
    configurations.removeChildren("device");
    me.copy_device_global_properties(config, configurations);
    var configured_devices = config.getChildren("device");
    forindex(var i; configured_devices) {
      var name_node = configured_devices[i].getNode("name");
      if(name_node == nil) continue;
      var name = name_node.getValue();
      if(name == nil or name == "") continue;

      var configuration = configurations.addChild("device");
      configuration.setValue("name", name);
      me.copy_device_configuration(configured_devices[i], configuration);
    }
    me.apply_device_configurations();
    if(notice == 1)
      gui.popupTip("Haptic device configuration loaded");
    return 1;
  },

  load_config_all: func {
    var success = me.load_config_aircraft(0);
    success = success + me.load_config_devices(0);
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
