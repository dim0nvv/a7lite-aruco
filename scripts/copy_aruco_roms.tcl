set root [file normalize [file join [file dirname [info script]] ..]]
foreach name {dictionary.hex quads.hex} {file copy -force [file join $root aruco rtl-model $name] [file join [pwd] $name]}
