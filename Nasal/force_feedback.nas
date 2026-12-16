# These includes are evaluated in the force_feedback namespace.
io.include("force_feedback_config.nas");
io.include("force_feedback_forces.nas");

var storage_path = nil;
var ff_menu_node = nil;

var update_interval = 0.05;

var enable_force_trim_aileron = nil;
var enable_force_trim_elevator = nil;
var enable_force_trim_rudder = nil;
var trim_rate = 0.045;

var origAileronTrim = controls.aileronTrim;
var origElevatorTrim = controls.elevatorTrim;
var origRudderTrim = controls.rudderTrim;

var main_init_listener = nil;
var load_conf_listener = nil;
var haptic_update_timer = nil;
var fdm_init_listener = nil;

var set_storage_path = func(path) {
  storage_path = path;
  force_feedback_config.set_storage_path(path);
};

var update_aircraft_setup = func {
  force_feedback_config.update_aircraft_setup();
};

var init_aircraft_setup = func {
  force_feedback_config.init_aircraft_setup();
};

var save_config_default = func {
  force_feedback_config.save_config_default();
};

var save_config_aircraft = func {
  force_feedback_config.save_config_aircraft();
};

var save_config_devices = func {
  force_feedback_config.save_config_devices();
};

var load_config_file = func(filename = "aircraft", notice = 1) {
  return force_feedback_config.load_config_file(filename, notice);
};

var load_config_default = func(notice = 1) {
  return force_feedback_config.load_config_default(notice);
};

var load_config_aircraft = func(notice = 1) {
  return force_feedback_config.load_config_aircraft(notice);
};

var load_config_devices = func(notice = 1) {
  return force_feedback_config.load_config_devices(notice);
};

var load_config_all = func {
  return force_feedback_config.load_config_all();
};

var load_config_after_reconf = func {
  force_feedback_config.load_config_after_reconf();
};

var update_forces = func {
  var haptic_node = props.globals.getNode("/haptic");
  force_feedback_forces.update(haptic_node,
                               force_feedback_config.get_force_parameters(),
                               getprop("/haptic/test-mode"),
                               update_interval);
};

var on_fdm_initialized = func {
  force_feedback_config.update_aircraft_setup();
  if(haptic_update_timer == nil) {
    haptic_update_timer = maketimer(update_interval, update_forces);
    haptic_update_timer.start();
  }
};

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

var force_feedback_main_init = func {
  force_feedback_config.init_aircraft_setup();

  enable_force_trim_aileron =
    props.globals.initNode("/haptic/enable-force-trim-aileron", 0, "BOOL");
  enable_force_trim_elevator =
    props.globals.initNode("/haptic/enable-force-trim-elevator", 0, "BOOL");
  enable_force_trim_rudder =
    props.globals.initNode("/haptic/enable-force-trim-rudder", 0, "BOOL");
  props.globals.initNode("/haptic/force-trim-aileron", 0.0, "DOUBLE");
  props.globals.initNode("/haptic/force-trim-elevator", 0.0, "DOUBLE");
  props.globals.initNode("/haptic/force-trim-rudder", 0.0, "DOUBLE");
  props.globals.initNode("/haptic/stick-force/trim-aileron", 0.0, "DOUBLE");
  props.globals.initNode("/haptic/stick-force/trim-elevator", 0.0, "DOUBLE");
  props.globals.initNode("/haptic/stick-force/trim-rudder", 0.0, "DOUBLE");
  props.globals.initNode("/haptic/test-mode", 0, "BOOL");

  force_feedback_config.load_config_devices(0);
  var devices_sent = props.globals.getValue("/haptic/devices-reconfigured");
  if(devices_sent == nil)
    props.globals.initNode("/haptic/devices-reconfigured", 0, "DOUBLE");
  else
    force_feedback_config.load_config_aircraft(0);

  if(load_conf_listener != nil) removelistener(load_conf_listener);
  load_conf_listener = setlistener("/haptic/devices-reconfigured",
                                   load_config_after_reconf);
  props.globals.initNode("/haptic/reconfigure", 2, "INT");

  var menunode = props.globals.getNode("/sim/menubar/default");
  ff_menu_node = menunode.addChild("menu", 0, 1);
  ff_menu_node.initNode("enabled", 1, "BOOL");
  ff_menu_node.initNode("name", "Force-feedback", "STRING");

  var childnode = ff_menu_node.addChild("item", 0, 1);
  childnode.initNode("enabled", 1, "BOOL");
  childnode.initNode("name", "force-feedback", "STRING");
  childnode.initNode("label", "Force-feedback options", "STRING");
  childnode.initNode("binding/command", "dialog-show", "STRING");
  childnode.initNode("binding/dialog-name", "force-feedback", "STRING");

  childnode = ff_menu_node.addChild("item", 0, 1);
  childnode.initNode("enabled", 1, "BOOL");
  childnode.initNode("name", "force-feedback-aircraft", "STRING");
  childnode.initNode("label", "Force-feedback aircraft setup", "STRING");
  childnode.initNode("binding/command", "dialog-show", "STRING");
  childnode.initNode("binding/dialog-name", "force-feedback-aircraft", "STRING");

  fgcommand("reinit", props.Node.new({subsystem:"gui"}));

  if(fdm_init_listener != nil) removelistener(fdm_init_listener);
  fdm_init_listener = setlistener("/sim/signals/fdm-initialized",
                                  on_fdm_initialized);
  if(getprop("/sim/signals/fdm-initialized"))
    on_fdm_initialized();
};

var unload = func() {
  ff_menu_node.remove();
  ff_menu_node = nil;

  if(main_init_listener) removelistener(main_init_listener);
  main_init_listener = nil;
  if(load_conf_listener) removelistener(load_conf_listener);
  load_conf_listener = nil;
  if(haptic_update_timer) {
    haptic_update_timer.stop();
    haptic_update_timer = nil;
  }
  if(fdm_init_listener) removelistener(fdm_init_listener);
  fdm_init_listener = nil;
};


main_init_listener = setlistener("/sim/signals/nasal-dir-initialized", force_feedback_main_init, 1);
