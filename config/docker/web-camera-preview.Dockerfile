FROM rm65-humble-rviz:local
COPY realman_web_control /opt/rm65_ws/src/driver/realman_web_control/realman_web_control
COPY realman_web_control/static /opt/rm65_ws/install/realman_web_control/share/realman_web_control/static
