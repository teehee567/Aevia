
The goal is to design and build a custom digital dashboard for a Miata equipped with a Haltech Nexus S2, integrating conventional instrumentation with motorsport-level data acquisition. Engine data will be obtained directly from the Haltech over CAN, while additional instrumentation will capture suspension displacement, ride height, chassis roll and pitch, acceleration, GPS position, vehicle speed and lap timing. aswell as an s15 using link g+,

The task is to establish the overall hardware and software architecture, determine how sensors interface with the system, define processing and storage requirements, and select suitable components. Consider whether dashboard rendering and data acquisition should use independent processors, and whether sensor acquisition should be centralised or distributed throughout the vehicle.

The data acquisition system must provide sufficient sampling frequency, measurement accuracy and timestamp synchronisation for meaningful vehicle dynamics analysis. Consider analogue signal conditioning, sensor calibration, GPS and IMU sensor fusion, suspension geometry, data logging formats and post-session telemetry analysis.

Hardware selection must prioritise reliability in a motorsport environment. Particular attention should be given to operating temperatures, solar loading, vibration, mechanical shock, connector retention, electrical transients, electromagnetic interference and passive cooling. Although formal automotive qualification is not required, there must be reasonable engineering confidence that the assembled system will remain reliable under sustained track use.



current dcided:

i.MX RT1176 main soc,
SiTime Super-TCXO for timing
um980 gps
sch16t-k01 imu
TIC12400-Q1 for automotive switch to allow for compatibility with stock dash.