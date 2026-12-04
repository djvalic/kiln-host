; Kiln v1.2.0-rc5, set 8: kiln-host chosen (the owner's plugins but
; spoolman; the fake kiln-host answers --unported with kiln-host's table,
; kept in the record); ENABLE_PLUGIN of plugins whose plugin.cfg sections
; kiln-host refuses: chamber (six: sensor types, one set again in an
; include, modules from an include and the SAVE_CONFIG block, comments;
; the first three and "and 3 more"), fine (temperature_combined outside
; a heater: nothing said), digits (extruder with an Arabic-Indic digit is a heater section)
EDGE_STATUS OBJECTS=ad5x_plugins
ENABLE_PLUGIN NAME=chamber RESTART=0
ENABLE_PLUGIN NAME=fine RESTART=0
ENABLE_PLUGIN NAME=digits RESTART=0
EDGE_STATUS OBJECTS=ad5x_plugins
