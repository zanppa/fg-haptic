# Variables, need to make controllable
var update_interval = 0.05;

# Defaults constants, will be overwritten in init
# These are calculated roughly for C172, which has
# aileron angles of 20 deg positive and -14 deg negative I think
# and Vne around 150 knots
# Stall AoA is assumed to be around 17-18 degrees, and stalls at about 22 deg
var aileron_max_deflection = 20.0*0.01745329;  # Degrees to radians
var elevator_max_deflection = 20.0*0.01745329;  # Deg to rad
var rudder_max_deflection = 20.0*0.01745329;  # Deg to rad
var aileron_gain = 0.05;
var elevator_gain = 0.05;
var g_force_gain = 0.003;
var rudder_gain = 3.0;
var slip_gain = 1.0;
var stall_AoA = 22.0*0.01745329;  # To rad
var pusher_start_AoA = 900.0*0.01745329; # To rad
var pusher_working_angle = 900.0*0.01745329; # Rad
var wing_shadow_AoA = 900.0*0.01745329; # Rad
var wing_shadow_angle = 900.0*0.01745329; # rad
var stick_shaker_AoA = 17.0*0.01745329; # rad
var stick_shaker_airspeed = 10.0;

var enable_force_trim_aileron = nil;
var enable_force_trim_elevator = nil;
var enable_force_trim_rudder = nil;
var aileron_trim_prop = nil;
var elevator_trim_prop = nil;
var rudder_trim_prop = nil;
var trim_rate = 0.045;

var origAileronTrim = controls.aileronTrim;
var origElevatorTrim = controls.elevatorTrim;
var origRudderTrim = controls.rudderTrim;

var test_duration = 0.0;
var missing_property_warnings = {};

var getprop_or_default = func(path, default_value) {
  var value = getprop(path);
  if(value != nil) return value;

  if(missing_property_warnings[path] == nil) {
    missing_property_warnings[path] = 1;
    logprint(LOG_INFO, "FG-haptic warning: missing property ", path,
             "; using a safe default");
  }
  return default_value;
};

###
# Update different forces

# Pilot G forces
var update_pilot_g = func(path) {
  var pilot_path = path.getNode("pilot");
  if(pilot_path == nil) return;  # Bail out if pilot forces are not supported

  # If gain is set to 0, effect is disabled so don't update
  #if(pilot_path.getNode("gain").getValue() < 0.001) return;

  var pilot_x = getprop_or_default("/accelerations/pilot/x-accel-fps_sec", 0);
  var pilot_y = getprop_or_default("/accelerations/pilot/y-accel-fps_sec", 0);
  var pilot_z = getprop_or_default("/accelerations/pilot/z-accel-fps_sec", -32.174);

  # 1 G = 1.0 at output

  pilot_x = pilot_x / 32.174;
  pilot_y = pilot_y / 32.174;
  pilot_z = (pilot_z + 32.174) / 32.174;

  # TODO: Axis mapping!
  # Default mapping, in haptic +Y is backwards and +X is to the left
  var axis_x = pilot_path.getNode("x");
  if(axis_x != nil) axis_x.setValue(-pilot_y); # Needs to be inverted

  var axis_y = pilot_path.getNode("y");
  if(axis_y != nil) axis_y.setValue(pilot_x);

  var axis_z = pilot_path.getNode("z");
  if(axis_z != nil) axis_z.setValue(pilot_z);
};


# Forces acting on the control stick
var update_stick_forces = func(path) {
  var stick_force_path = path.getNode("stick-force");
  if(stick_force_path == nil) return;

  #if(stick_force_path.getNode("gain").getValue() < 0.001) return;

  var airspeed = getprop_or_default("/velocities/airspeed-kt", 0);
  var AoA = getprop_or_default("/orientation/alpha-deg", 0)*0.01745329;
  var slip_angle = getprop_or_default("/orientation/side-slip-deg", 0)*0.01745329;
  var density = getprop_or_default("/environment/density-slugft3", 0);
  var g_force = getprop_or_default("/accelerations/pilot/z-accel-fps_sec", -32.174) + 32.174;

  # Basic forces from air flow, taking slip into account if desirable
  # 0.5 * air_density * airspeed^2 * drag_coeff (assuming 2) * Area
  var base_force = density * airspeed * airspeed;

  # Slip gain, unity when air stream is perpendicular to the control surfaces (slip = 0)
  var slip_coeff = 1.0 - slip_gain * math.clamp(1.0 - math.cos(slip_angle), 0.0, 1.0);

  # In normal mode the spring effect force gain depends only on
  # airspeed, density and surface area. Stick calculates the actual
  # force based on stick deviation from center
  var aileron_base_force = base_force * aileron_gain;
  var elevator_base_force = base_force * elevator_gain;
  var rudder_base_force = base_force * rudder_gain;


  # Stall condition, assuming rudder wont stall
  # A smooth "step" function going from 1 to 0 at deep stall
  # the stick forces are zero
  var stall_coeff = 0.0;
  if(stall_AoA > 0) {
    stall_coeff = AoA / stall_AoA;
    stall_coeff = stall_coeff * stall_coeff * stall_coeff * stall_coeff;
    stall_coeff = math.clamp(stall_coeff, 0.0, 1.0);
  }

  elevator_base_force = elevator_base_force * (1 - stall_coeff);
  aileron_base_force = aileron_base_force * (1 - stall_coeff);


  # Wing shadowing effect, parabolic function going from 1 to 0 and back to 1
  if(wing_shadow_AoA != nil and wing_shadow_angle != nil)
  {
    if(AoA > wing_shadow_AoA and AoA < wing_shadow_AoA + wing_shadow_angle)
    {
      var shadow = (AoA - wing_shadow_AoA - 0.5 * wing_shadow_angle);
      shadow = shadow / (wing_shadow_angle * 0.5);
      shadow = shadow * shadow;
      shadow = math.clamp(shadow, 0.0, 1.0);
      elevator_base_force = elevator_base_force * shadow;
    }
  }



  # In alternate mode the control surface forces are done using constant force
  # so we need to calculate the actual force based on surface angles etc.
  # This also takes trim into account as it works as an offset to the force zero angle

  var aileron_trim = getprop_or_default("/haptic/force-trim-aileron", 0);
  var elevator_trim = getprop_or_default("/haptic/force-trim-elevator", 0);
  var rudder_trim = getprop_or_default("/haptic/force-trim-rudder", 0);
  var aileron_angle = (getprop_or_default("/controls/flight/aileron", 0) + aileron_trim) * aileron_max_deflection;
  var elevator_angle = (getprop_or_default("/controls/flight/elevator", 0) + elevator_trim) * elevator_max_deflection;
  var rudder_angle = (getprop_or_default("/controls/flight/rudder", 0) + rudder_trim) * rudder_max_deflection;

  # TODO: Check whether AoA and slip angle should be + or -!
  elevator_angle = elevator_angle + AoA;
  rudder_angle = rudder_angle - slip_angle;

  var aileron_force = aileron_base_force * math.sin(aileron_angle) * slip_coeff;
  
  var elevator_force = elevator_base_force * math.sin(elevator_angle) * slip_coeff;
  elevator_force = elevator_force + g_force_gain * g_force;

  var rudder_force = rudder_base_force * math.sin(rudder_angle);

  # Stick pusher, only works in alternate mode currently
  if(pusher_start_AoA != nil and pusher_start_AoA > 0 and pusher_working_angle != nil and pusher_working_angle > 0.1) {
    if(AoA > pusher_start_AoA) {
      var pusher_add = ((AoA - pusher_start_AoA) / pusher_working_angle);
      pusher_add = math.clamp(pusher_add, 0.0, 1.0);
      elevator_force = elevator_force - pusher_add;
    }
  }

  # Simulator axis, mapped to joystick axis in fg-haptic executable
  var axis_x = stick_force_path.getNode("aileron-alt", 1);
  if(axis_x != nil) axis_x.setValue(aileron_force);

  var axis_y = stick_force_path.getNode("elevator-alt", 1);
  if(axis_y != nil) axis_y.setValue(elevator_force);

  var axis_z = stick_force_path.getNode("rudder-alt", 1);
  if(axis_z != nil) axis_z.setValue(rudder_force);



  # Normal mode using spring effect
  # Spring force is basically just the base force, i.e. airspeed squared

  # Scale according to max deflection to have approximately same scaling as alternate mode
  aileron_force = aileron_base_force * math.sin(aileron_max_deflection);
  elevator_force = elevator_base_force * math.sin(elevator_max_deflection);
  rudder_force = rudder_base_force * math.sin(rudder_max_deflection);

  # Apply effect of slip to aileron and elevator also here
  aileron_force = aileron_force * slip_coeff;
  elevator_force = elevator_force * slip_coeff;

  # Simulator axis, mapped to joystick axis in fg-haptic executable
  var axis_x = stick_force_path.getNode("aileron", 1);
  if(axis_x != nil) axis_x.setValue(aileron_force);

  var axis_y = stick_force_path.getNode("elevator", 1);
  if(axis_y != nil) axis_y.setValue(elevator_force);

  var axis_z = stick_force_path.getNode("rudder", 1);
  if(axis_z != nil) axis_z.setValue(rudder_force);



  # Trim is handled differently if normal mode is enabled
  # trim changes the stick zero offset position
  var axis_x = stick_force_path.getNode("trim-aileron", 1);
  if(axis_x != nil) axis_x.setValue(aileron_trim);
  var axis_y = stick_force_path.getNode("trim-elevator", 1);
  if(axis_y != nil) axis_y.setValue(-elevator_trim);  # Needs to be inverted
  var axis_z = stick_force_path.getNode("trim-rudder", 1);
  if(axis_z != nil) axis_z.setValue(rudder_trim);


  # Stick shaker, only if airspeed is > 10 knots or other predefined value
  if(AoA > stick_shaker_AoA and airspeed > stick_shaker_airspeed)
  {
    setprop("/haptic/stick-shaker/trigger", 1);
  } else {
    setprop("/haptic/stick-shaker/trigger", 0);
  }
};


# Ground rumble
var update_ground_rumble = func(path) {
  var rumble_path = path.getNode("ground-rumble");
  if(rumble_path == nil) return;  # Bail out if rumble forces are not supported

  var period = 0.0;

  # Only do stuff if there is weigh on wheels
  if(getprop_or_default("/gear/gear/wow", 0)) {
    var groundspeed = getprop_or_default("/velocities/groundspeed-kt", 0);
    if(groundspeed > 3.0 )
      period = 40000.0 / groundspeed;
  }

  var period_node = rumble_path.getNode("period");
  if(period_node != nil) period_node.setValue(period); # Needs to be inverted
};



# Test mode
var run_test_mode = func(path) {
  var x = 0.0;
  var y = 0.0;
  var z = 0.0;
  var shaker = 0;

  if(path == nil) return;
  var stick_force_path = path.getNode("stick-force");

  if(test_duration < 10)
  {
    # Test constant force
    x = math.sin(3.14159*test_duration/5.0);
    y = math.cos(3.14159*test_duration/5.0);
    z = math.sin(3.14159*test_duration/5.0);
  }
  else if(test_duration < 16)
  {
    # Test stick shaker
    shaker = 1;
  }
  else
  {
    # Loop
    test_duration = 0.0;
  }

  # Set parameters
  if(stick_force_path != nil) {
    var axis_x = stick_force_path.getNode("aileron", 1);
    var axis_y = stick_force_path.getNode("elevator", 1);
    var axis_z = stick_force_path.getNode("rudder", 1);
    if(axis_x != nil) axis_x.setValue(x);
    if(axis_y != nil) axis_y.setValue(y);
    if(axis_z != nil) axis_z.setValue(z);
  }
  setprop("/haptic/stick-shaker/trigger", shaker);

  test_duration = test_duration + update_interval;
};



# Main loop
var update_forces = func {
  # Loop through every device
  var haptic_node = props.globals.getNode("/haptic");
  var test_mode = getprop("/haptic/test-mode");

  if(!test_mode)
  {
    if(haptic_node != nil)
    {
      update_pilot_g(haptic_node);
      update_stick_forces(haptic_node);
      update_ground_rumble(haptic_node);
    }
  } else {
    run_test_mode(haptic_node);
  }

  # Reset timer
  #settimer(update_forces, update_interval);
};


###
# Force trim functions
controls.aileronTrim = func(rate) {
  if(!enable_force_trim_aileron.getValue()) {
    origAileronTrim(rate);
    setprop("/haptic/force-trim-aileron", 0.0);
  } else {
    controls.slewProp("/haptic/force-trim-aileron", trim_rate*rate);
  }
};
controls.elevatorTrim = func(rate) {
  if(!enable_force_trim_elevator.getValue()) {
    origElevatorTrim(rate);
    setprop("/haptic/force-trim-elevator", 0.0);
  } else {
    controls.slewProp("/haptic/force-trim-elevator", trim_rate*rate);
  }
};
controls.rudderTrim = func(rate) {
  if(!enable_force_trim_rudder.getValue()) {
    origRudderTrim(rate);
    setprop("/haptic/force-trim-rudder", 0.0);
  } else {
    controls.slewProp("/haptic/force-trim-rudder", trim_rate*rate);
  }
};


var save_config_default = func {
  # Save configuration of all devices as a default

  var filename = getprop("/sim/fg-home") ~ "/Export/haptic-default.xml";
  if(io.write_properties( path: filename, prop: "/haptic" ) != nil) {
    gui.popupTip("Haptic default configuration saved succesfully");
  } else {
    gui.popupTip("Error while saving configuration");
  }
};

var save_config_aircraft = func {
  # Save configuration of all devices for this aircraft

  var filename = getprop("/sim/fg-home") ~ "/Export/haptic-" ~ getprop("/sim/aircraft-id") ~ ".xml";
  if(io.write_properties( path: filename, prop: "/haptic" ) != nil) {
    gui.popupTip("Haptic aircraft configuration saved succesfully");
  } else {
    gui.popupTip("Error while saving configuration");
  }
};


var load_config_file = func(filename = "default", notice = 1) {
  var value = nil;

  # Load default configuration from exported XML
  var hapticNode = props.globals.getNode("/haptic");

  var filename = getprop("/sim/fg-home") ~ "/Export/haptic-" ~ filename ~".xml";
  var config = io.read_properties( path: filename);
  if(config == nil) {
    if(notice == 1)
      gui.popupTip("Could not load force-feedback configuration: " ~ filename);
    return 0;
  }

  # Set global properties according to saved file
  value = config.getValue("enable-force-trim-aileron");
  if(value != nil) hapticNode.setValue("enable-force-trim-aileron", value);
  value = config.getValue("enable-force-trim-elevator");
  if(value != nil) hapticNode.setValue("enable-force-trim-elevator", value);
  value = config.getValue("enable-force-trim-rudder");
  if(value != nil) hapticNode.setValue("enable-force-trim-rudder", value);

  # Update device parameters if matching device is found
  var devices = hapticNode.getChildren("device");
  var old_devices = config.getChildren("device");
  forindex(var i; old_devices)
  {
    # Find matching device name
    var index = nil;
    #props.dump(old_devices[i]);
    forindex(var j; devices)
    {
      if(devices[j].getNode("name").getValue() == old_devices[i].getNode("name").getValue()) {
        index = j;
        break;
      }
    }
    if(index ==  nil) continue;   # No matching device found

    # Fill device parameter properties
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

  # Update aircraft setup if in config
  var ac_setup = config.getNode("aircraft-setup");
  if(ac_setup != nil) {
    value = ac_setup.getValue("aileron-max-deflection-deg");
    if(value != nil) hapticNode.setValue("aircraft-setup/aileron-max-deflection-deg", value);
    value = ac_setup.getValue("elevator-max-deflection-deg");
    if(value != nil) hapticNode.setValue("aircraft-setup/elevator-max-deflection-deg", value);
    value = ac_setup.getValue("rudder-max-deflection-deg");
    if(value != nil) hapticNode.setValue("aircraft-setup/rudder-max-deflection-deg", value);

    value = ac_setup.getValue("aileron-gain");
    if(value != nil) hapticNode.setValue("aircraft-setup/aileron-gain", value);
    value = ac_setup.getValue("elevator-gain");
    if(value != nil) hapticNode.setValue("aircraft-setup/elevator-gain", value);
    value = ac_setup.getValue("rudder-gain");
    if(value != nil) hapticNode.setValue("aircraft-setup/rudder-gain", value);
    value = ac_setup.getValue("g-force-gain");
    if(value != nil) hapticNode.setValue("aircraft-setup/g-force-gain", value);
    value = ac_setup.getValue("slip-gain");
    if(value != nil) hapticNode.setValue("aircraft-setup/slip-gain", value);

    value = ac_setup.getValue("stall-AoA");
    if(value != nil) hapticNode.setValue("aircraft-setup/stall-AoA", value);
    value = ac_setup.getValue("pusher-start-AoA");
    if(value != nil) hapticNode.setValue("aircraft-setup/pusher-start-AoA", value);
    value = ac_setup.getValue("pusher-working-angle-deg");
    if(value != nil) hapticNode.setValue("aircraft-setup/pusher-working-angle-deg", value);
    value = ac_setup.getValue("wing-shadow-AoA");
    if(value != nil) hapticNode.setValue("aircraft-setup/wing-shadow-AoA", value);
    value = ac_setup.getValue("wing-shadow-angle-deg");
    if(value != nil) hapticNode.setValue("aircraft-setup/wing-shadow-angle-deg", value);
    value = ac_setup.getValue("stick-shaker-AoA");
    if(value != nil) hapticNode.setValue("aircraft-setup/stick-shaker-AoA", value);

    # Apply the variables
    update_aircraft_setup();
  }

  # Update dialog
  if(notice == 1)
    gui.popupTip("Force-feedback configuration loaded");
  return 1
};

# Load default haptic configuration from file
var load_config_default = func(notice = 1) {
  return load_config_file("default", notice);
};

# Load aircraft specific configuration from file
var load_config_aircraft = func(notice = 1) {
  return load_config_file(getprop("/sim/aircraft-id"), notice);
};

# Load first the default, then the aircraft specific configuration
# This is intended for when the simulation first starts and devices
# are written to flightgear from fg-haptic
var load_config_all = func {
  var success = 0;
  success = load_config_default(0);
  success = success + load_config_aircraft(0);

  if(success == 0)
    gui.popupTip("Force feedback configuration could not be loaded");
  else
    gui.popupTip("Force feedback configuration loaded!");

  return success;
};

# Load config file after devices have been written by fg-haptic
# and then ask fg-haptic to read the configuration back
var load_config_after_reconf = func {
  if(getprop("/haptic/devices-reconfigured") < 1)
    return;

  setprop("/haptic/devices-reconfigured", 0);	# Mark that this has been handled
  if(load_config_all() > 0)
    setprop("/haptic/reconfigure", 1);	# Ask fg-haptic to read loaded configuration if config was loaded
};

###
# Update aircraft setup from haptic tree
var update_aircraft_setup = func {
  # Read aircraft setup
  aileron_max_deflection = getprop_or_default("/haptic/aircraft-setup/aileron-max-deflection-deg",
                                               aileron_max_deflection / 0.01745329)*0.01745329;
  elevator_max_deflection = getprop_or_default("/haptic/aircraft-setup/elevator-max-deflection-deg",
                                                elevator_max_deflection / 0.01745329)*0.01745329;
  rudder_max_deflection = getprop_or_default("/haptic/aircraft-setup/rudder-max-deflection-deg",
                                              rudder_max_deflection / 0.01745329)*0.01745329;

  aileron_gain = getprop_or_default("/haptic/aircraft-setup/aileron-gain", aileron_gain);
  elevator_gain = getprop_or_default("/haptic/aircraft-setup/elevator-gain", elevator_gain);
  rudder_gain = getprop_or_default("/haptic/aircraft-setup/rudder-gain", rudder_gain);
  g_force_gain = getprop_or_default("/haptic/aircraft-setup/g-force-gain", g_force_gain);
  slip_gain = getprop_or_default("/haptic/aircraft-setup/slip-gain", slip_gain);

  stall_AoA = getprop_or_default("/haptic/aircraft-setup/stall-AoA",
                                 stall_AoA / 0.01745329)*0.01745329;
  pusher_start_AoA = getprop_or_default("/haptic/aircraft-setup/pusher-start-AoA",
                                        pusher_start_AoA / 0.01745329)*0.01745329;
  pusher_working_angle = getprop_or_default("/haptic/aircraft-setup/pusher-working-angle-deg",
                                             pusher_working_angle / 0.01745329)*0.01745329;
  wing_shadow_AoA = getprop_or_default("/haptic/aircraft-setup/wing-shadow-AoA",
                                       wing_shadow_AoA / 0.01745329)*0.01745329;
  wing_shadow_angle = getprop_or_default("/haptic/aircraft-setup/wing-shadow-angle-deg",
                                         wing_shadow_angle / 0.01745329)*0.01745329;
  stick_shaker_AoA = getprop_or_default("/haptic/aircraft-setup/stick-shaker-AoA",
                                        stick_shaker_AoA / 0.01745329)*0.01745329;
  stick_shaker_airspeed = getprop_or_default("/haptic/aircraft-setup/stick-shaker-airspeed",
                                              stick_shaker_airspeed);
};

##
# Initialize default variables
var init_aircraft_setup = func() {
  props.globals.initNode("/haptic/aircraft-setup/aileron-max-deflection-deg", aileron_max_deflection/0.01745329, "DOUBLE");
  props.globals.initNode("/haptic/aircraft-setup/elevator-max-deflection-deg", elevator_max_deflection/0.01745329, "DOUBLE");
  props.globals.initNode("/haptic/aircraft-setup/rudder-max-deflection-deg", rudder_max_deflection/0.01745329, "DOUBLE");

  props.globals.initNode("/haptic/aircraft-setup/aileron-gain", aileron_gain, "DOUBLE");
  props.globals.initNode("/haptic/aircraft-setup/elevator-gain", elevator_gain, "DOUBLE");
  props.globals.initNode("/haptic/aircraft-setup/rudder-gain", rudder_gain, "DOUBLE");
  props.globals.initNode("/haptic/aircraft-setup/g-force-gain", g_force_gain, "DOUBLE");
  props.globals.initNode("/haptic/aircraft-setup/slip-gain", slip_gain, "DOUBLE");

  props.globals.initNode("/haptic/aircraft-setup/stall-AoA", stall_AoA/0.01745329, "DOUBLE");
  props.globals.initNode("/haptic/aircraft-setup/pusher-start-AoA", pusher_start_AoA/0.01745329, "DOUBLE");
  props.globals.initNode("/haptic/aircraft-setup/pusher-working-angle-deg", pusher_working_angle/0.01745329, "DOUBLE");
  props.globals.initNode("/haptic/aircraft-setup/wing-shadow-AoA", wing_shadow_AoA/0.01745329, "DOUBLE");
  props.globals.initNode("/haptic/aircraft-setup/wing-shadow-angle-deg", wing_shadow_angle/0.01745329, "DOUBLE");
  props.globals.initNode("/haptic/aircraft-setup/stick-shaker-AoA", stick_shaker_AoA/0.01745329, "DOUBLE");
  props.globals.initNode("/haptic/aircraft-setup/stick-shaker-airspeed", stick_shaker_airspeed, "DOUBLE");
};


var load_conf_listener = nil;
var haptic_update_timer = nil;
var fdm_init_listener = nil;

var force_feedback_fdm_init = func {
  update_aircraft_setup();
  if(haptic_update_timer == nil) {
    haptic_update_timer = maketimer(update_interval, update_forces);
    haptic_update_timer.start();
  }
};

###
# Main initialization
var force_feedback_main_init = func() {
  # Add default parameters to property tree
  
  init_aircraft_setup();

  enable_force_trim_aileron = props.globals.initNode("/haptic/enable-force-trim-aileron", 0, "BOOL");
  enable_force_trim_elevator = props.globals.initNode("/haptic/enable-force-trim-elevator", 0, "BOOL");
  enable_force_trim_rudder = props.globals.initNode("/haptic/enable-force-trim-rudder", 0, "BOOL");
  aileron_trim_prop = props.globals.initNode("/haptic/force-trim-aileron", 0.0, "DOUBLE");
  elevator_trim_prop = props.globals.initNode("/haptic/force-trim-elevator", 0.0, "DOUBLE");
  rudder_trim_prop = props.globals.initNode("/haptic/force-trim-rudder", 0.0, "DOUBLE");
  props.globals.initNode("/haptic/stick-force/trim-aileron", 0.0, "DOUBLE"); # Used when stick is in normal mode only
  props.globals.initNode("/haptic/stick-force/trim-elevator", 0.0, "DOUBLE"); # --"--
  props.globals.initNode("/haptic/stick-force/trim-rudder", 0.0, "DOUBLE");	# --"--

  props.globals.initNode("/haptic/test-mode", 0, "BOOL");
    
  var devices_sent = props.globals.getValue("/haptic/devices-reconfigured");
  if(devices_sent == nil) props.globals.initNode("/haptic/devices-reconfigured", 0, "DOUBLE");
  else load_config_default();
  
  # When devices are written the first time, load the saved configuration from disk
  if(load_conf_listener != nil) removelistener(load_conf_listener);
  load_conf_listener = setlistener("/haptic/devices-reconfigured", load_config_after_reconf);

  # Request fg-haptic to send device data
  props.globals.initNode("/haptic/reconfigure", 2, "INT");
  
  # Add dialog to menu
  # Append a completely new menu for force feedback/haptic
  var menunode = props.globals.getNode("/sim/menubar/default");
  menunode = menunode.addChild("menu", 0, 1);	# Append as new menu
  menunode.initNode("enabled", 1, "BOOL");
  menunode.initNode("name", "Force-feedback", "STRING");

  var childnode = menunode.addChild("item", 0, 1);	# New menuitem as first item
  childnode.initNode("enabled", 1, "BOOL");
  childnode.initNode("name", "force-feedback", "STRING");
  childnode.initNode("label", "Force-feedback options", "STRING");
  childnode.initNode("binding/command", "dialog-show", "STRING");
  childnode.initNode("binding/dialog-name", "force-feedback", "STRING");

  var childnode = menunode.addChild("item", 0, 1);	# New menuitem as first item
  childnode.initNode("enabled", 1, "BOOL");
  childnode.initNode("name", "force-feedback-aircraft", "STRING");
  childnode.initNode("label", "Force-feedback aircraft setup", "STRING");
  childnode.initNode("binding/command", "dialog-show", "STRING");
  childnode.initNode("binding/dialog-name", "force-feedback-aircraft", "STRING");

  #props.globals.getNode("/sim/menubar/default/menu[9]/item[99]/enabled", 1).setBoolValue(1);
  #props.globals.getNode("/sim/menubar/default/menu[9]/item[99]/name", 1).setValue("force-feedback");
  #props.globals.getNode("/sim/menubar/default/menu[9]/item[99]/label", 1).setValue("Force feedback options");
  #props.globals.getNode("/sim/menubar/default/menu[9]/item[99]/binding/command", 1).setValue("dialog-show");
  #props.globals.getNode("/sim/menubar/default/menu[9]/item[99]/binding/dialog-name", 1).setValue("force-feedback");
  #gui.menubind("Force feedback", "dialogs.force-feedback.open()");

  # Reload menu so the new item will appear
  fgcommand("reinit", props.Node.new({subsystem:"gui"}));

  # Start force updates only when FDM data is ready.
  if(fdm_init_listener != nil) removelistener(fdm_init_listener);
  fdm_init_listener = setlistener("/sim/signals/fdm-initialized", force_feedback_fdm_init);
  if(getprop("/sim/signals/fdm-initialized"))
    force_feedback_fdm_init();
};


# Default initialization if manual installation
setlistener("/sim/signals/nasal-dir-initialized", force_feedback_main_init, 1);
