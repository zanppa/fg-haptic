var main = func(addon) {
    var storage = addon.createStorageDir();

    logprint(LOG_INFO, "FG-haptic addon initialized from path ", addon.basePath);
    io.load_nasal(addon.basePath ~ "/Nasal/force_feedback.nas");
    force_feedback.set_storage_path(storage);
    #setlistener("/sim/signals/nasal-dir-initialized", force_feedback.force_feedback_main_init);

    #var protocol_path = addon.basePath ~ "/Protocol/ff-protocol";  # TODO: This does not work in FG 2024.1
    var protocol_path = "ff-protocol"; # The XML file needs to be copied by hand :(


    # Start the generic I/O channel with the packaged ff-protocol.xml
    var ok = fgcommand("add-io-channel", props.Node.new({
        "config": "generic,socket,out,20,localhost,5402,udp," ~ protocol_path,
        "name": "force-feedback-channel"
    }));

    if (!ok) {
        logprint(LOG_ALERT, "FG-haptic: Failed to start generic ff-protocol channel.");
    }

    # Start the telnet channel
    ok = fgcommand("add-io-channel", props.Node.new({"config":"telnet,5401", "name":"force-feedback-config"}));

    if (!ok) {
        logprint(LOG_ALERT, "FG-haptic: Failed to start telnet channel.");
    }

    print("Haptic loaded");
}


var unload = func(addon) {
    force_feedback.unload();

    # Clean up the I/O channels when the add-on is unloaded or FlightGear resets
    fgcommand("remove-io-channel", props.Node.new({
        "name": "force-feedback-channel"
    }));
    fgcommand("remove-io-channel", props.Node.new({
        "name": "force-feedback-config"
    }));
};
