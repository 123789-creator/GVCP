        // Consume GVCP motor tests before Rover can arm or drive unrelated PWM outputs.
        if (rover.g2.gvcp.enabled()) {
            const bool preview = rover.g2.gvcp.button_preview(packet.param1, packet.param2,
                                                             packet.param3, packet.param4);
            if (preview) {
                GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "GVCP preview: %s", rover.g2.gvcp.block_reason());
            } else {
                GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "GVCP denied: %s", rover.g2.gvcp.block_reason());
            }
            return MAV_RESULT_DENIED;
        }
