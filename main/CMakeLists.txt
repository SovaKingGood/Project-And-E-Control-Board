idf_component_register(
    SRCS "servo_control.c" "system_init.c" "console.c" "control.c" "audio_player.c" "main.c" 
         "accelerometer.c" 
        
         "espnow_comm.c"
         "fft_processor.c"
         "system_monitor.c"
        
    INCLUDE_DIRS "."
)


