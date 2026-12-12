%% firehawk_params.m
% All FireHawk parameters in one struct, fh. Run this first (the Simulink models call it too).
%
% SI units, lengths in meters. x is measured aft from the fuselage front face.
% +de = nose-up elevator.
% Linear states (firehawk_plant):  [du; alpha; q; theta]
% Nonlinear states (firehawk_eom): [V; alpha; q; theta; h; xpos; prop speed]

%% Flight condition
fh.rho = 1.20;            % [kg/m^3] air density (sea level, 20 C = 1.204)
fh.V   = 18;              % [m/s] cruise (stall ~9.9 m/s, best range ~14 m/s)

%% Wing geometry (AE: chord Nov 12, span Nov 17). Rectangular, no taper.
%  Leading-edge position is still the Oct 21 Onshape value, confirm with AE.
IN = 0.0254;              % inches -> meters
fh.b_w    = 80.000*IN;    % [m] wingspan, tip to tip            (AE, Nov 17)
fh.cr_w   = 10.000*IN;    % [m] root chord (center)             (AE, Nov 12)
fh.cb_w   = 10.000*IN;    % [m] chord where a taper would start (no taper: same as root)
fh.y_brk  = 17.996*IN;    % [m] center -> start of taper (unused while all chords are equal)
fh.ct_w   = 10.000*IN;    % [m] tip chord                       (AE, Nov 12)
fh.x_le_w = 10.902*IN;    % [m] nose face -> wing leading edge  (Oct 21, confirm)

%% Horizontal tail, NACA 0009 (AE, Nov 17: 6 in chord)
%  Span and leading-edge position are still the Oct 21 Onshape values.
fh.b_t      = 20.020*IN;  % [m] horizontal tail span
fh.cr_t     = 6.000*IN;   % [m] tail root chord                 (AE, Nov 17)
fh.ct_t     = 6.000*IN;   % [m] tail tip chord                  (AE, Nov 17)
fh.x_le_t   = 43.984*IN;  % [m] nose face -> tail leading edge (root)
fh.ce_ratio = 0.30;       % [-] elevator chord / tail chord (assumed: elevator not drawn yet)

%% Mass properties, from the Weights tab of the Master-Parameters-Sheet (Nov 27)
%  Structure masses are AE estimates until parts are weighed. fh.mass is the sum.
mass_items = { ...      % kept outside fh: Simulink can't take a cell array inside fh
  % Structure (AE estimates)
  'Wing',                                   1.000, 'AE estimate, Nov 27';
  'Fuselage',                               0.4032,'AE estimate, Nov 27';
  'Tail boom',                              0.100, 'AE estimate';
  'Tail surfaces',                          0.327, 'AE estimate, Nov 27';
  % Battery and propulsion (ME BOM)
  'Battery: Turnigy 12000 mAh 6S 12C',      1.650, 'SpeedyFPV listing';
  'Motor: Admiral GP10 5030-400Kv',         0.396, 'Motion RC spec';
  'ESC: ZTW Mantis G2 45A (4 A SBEC)',      0.043, 'BuddyRC spec';
  'Prop: APC 12x8E',                        0.035, 'estimate';
  'Prop hub/adapter',                       0.015, 'estimate';
  'XT90-XT60 adapter, leads, bullets',      0.020, 'estimate';
  % Avionics (ECE BOM)
  'Pixhawk 6C Mini (Model A)',              0.0424,'Holybro spec';
  'PM02 V3 power module',                   0.020, 'GetFPV spec';
  'M10 V2 GPS',                             0.0368,'Holybro spec';
  'Airspeed sensor MS5525DSO + pitot',      0.015, 'estimate';
  'DBR4 ExpressLRS receiver',               0.010, 'estimate';
  'Remote ID (with case)',                  0.0275,'Holybro spec';
  'Raspberry Pi 5 8GB',                     0.046, 'estimate';
  'Pi 5 Active Cooler',                     0.020, 'estimate';
  'Pi AI HAT+ (if used)',                   0.015, 'estimate';
  'TOPDON TC001 thermal camera',            0.030, 'TOPDON spec';
  '5 V 5 A regulator (Pi)',                 0.010, 'estimate';
  '6 V servo UBEC (Hobbywing UBEC 5A V2)',  0.021, 'Hobbywing spec';
  'Servos: 6x Xwave X20MG (17 g each)',     0.102, 'Motion RC spec (BOM still lists SG90, 9 g each)';
  'WFB-NG WiFi card (air side), if flown',  0.000, 'NOT INCLUDED: add its weight if it flies';
  'Wiring, connectors, PDB, mounts',        0.060, 'estimate' };
fh.mass = sum([mass_items{:,2}]);   % [kg] 4.445
%  Inertias are computed below in "Mass layout", once the CG is known.
fh.SM_target = -0.05;     % [-] static margin target: 5% MAC unstable (SR-10)
fh.SM_aft    = -0.08;     % [-] aft CG limit, 8% MAC unstable. With the target this is a +/-0.3 in CG window.
fh.x_cg = 0.381;          % [m] first guess, recomputed from SM_target once the neutral point is known

%% Aerodynamic assumptions (refine later with XFLR5/AVL or flight data)
fh.CD0     = 0.035;       % [-] zero-lift drag coefficient
fh.e       = 0.80;        % [-] Oswald efficiency
fh.eta_t   = 0.90;        % [-] tail dynamic-pressure ratio
fh.dhn_fus = -0.05;       % [-] fuselage moves the NP forward ~5% of MAC (rule of thumb)

%% Roll and yaw. Geometry from AE (Nov 17). Rudder, ailerons and inertias are still estimates.
fh.dihedral  = deg2rad(5);    % [rad] wing dihedral, each side (AE, Nov 17)
fh.z_wing    = 3.0*IN;        % [m]   wing height above the fuselage centerline, + = high wing (AE, Nov 27)
fh.b_v       = 8.0*IN;        % [m]   vertical tail height                                    (AE, Nov 17)
fh.cr_v      = 4.0*IN;        % [m]   vertical tail root chord                                (AE, Nov 17)
fh.ct_v      = 4.0*IN;        % [m]   vertical tail tip chord                                 (AE, Nov 17)
fh.x_le_v    = 52.0*IN;       % [m]   nose face -> vertical tail leading edge at the root (AE, Nov 17, confirm)
fh.z_v       = 4.0*IN;        % [m]   height of the vertical tail's center of area above the CG
fh.cr_ratio  = 0.45;          % [-]   rudder chord / vertical tail chord
fh.dr_max    = deg2rad(25);   % [rad] rudder travel limit
fh.ail_y1    = 0.55;          % [-]   aileron inboard end, as a fraction of the half-span
fh.ail_y2    = 0.95;          % [-]   aileron outboard end
fh.ca_ratio  = 0.25;          % [-]   aileron chord / wing chord
fh.da_max    = deg2rad(25);   % [rad] aileron travel limit, each side
fh.fus_L     = 23.5*IN;       % [m]   fuselage pod length                                      (AE, Nov 17)
fh.fus_w     = 5.0*IN;        % [m]   fuselage max width                                       (AE, Nov 17)
fh.fus_h     = 6.0*IN;        % [m]   fuselage max height                                      (AE, Nov 17)
fh.fus_vol   = 0.70*fh.fus_L*fh.fus_w*fh.fus_h;   % [m^3] fuselage pod volume (the box, 70% full) = 0.0081
fh.fus_d     = sqrt(fh.fus_w*fh.fus_h);           % [m]   average fuselage diameter, for the wing-height effect
%  Roll autopilot:  da = s * [ Kphi*(phi_ref - phi) - Kp_roll*p ],  rudder:  dr = -s * Kr_yaw * r_washed + K_ari * da
fh.Kphi      = 0.60;          % [rad/rad]     aileron per rad of bank error
fh.Kp_roll   = 0.08;          % [rad/(rad/s)] roll-rate damping
fh.Kr_yaw    = 0.15;          % [rad/(rad/s)] yaw damper gain (0 = off)
fh.K_ari     = 1.0;           % [-]   rudder per unit of aileron command, cuts sideslip in roll ~ KFF_RDDRMIX
fh.tau_wash  = 1.0;           % [s]   yaw damper washout, so it ignores steady turning
fh.phi_max   = deg2rad(35);   % [rad] bank limit for turns                                 ~ ArduPlane ROLL_LIMIT_DEG
fh.turn_comp = 1;             % [-]   1 = pitch loop is fed the pitch rate a turn needs (firehawk_turn_check), 0 = off

%% Actuator (servo) - measure these on the bench (Block 1, item 4)
fh.tau_servo  = 0.05;            % [s]     first-order servo lag
fh.servo_rate = deg2rad(600);    % [rad/s] servo slew-rate limit: Xwave X20MG 0.10 s/60 deg at 6 V
fh.de_max     = deg2rad(25);     % [rad]   elevator travel limit

%% Flight computer timing
fh.Ts           = 0.02;   % [s] controller period. Match ArduPlane SCHED_LOOP_RATE (1/Ts Hz)
fh.delaySamples = 1;      % [samples] computation + sensor latency

%% Pitch controller: PI on pitch attitude + pitch-rate damping
%  de = s * [ Kp*(theta_ref - theta) + Ki*integral(theta_ref - theta) - Kq*q ]
%  Retuned Nov 27 for the new weights (pitch inertia 0.18 -> 0.39). Picked for 45 deg of
%  phase margin with two samples of delay at both CG limits, plus height hold in gusts.
fh.Kp      = 0.30;        % [rad/rad]
fh.Ki      = 0.21;        % [1/s]
fh.Kq      = 0.12;        % [rad/(rad/s)]
fh.int_lim = deg2rad(10); % [rad] integrator anti-windup limit
%  Airspeed scaling: the output is multiplied by s = (V_scale/V)^gs_pow, limited to
%  gs_min..gs_max (firehawk_gain_scale.m), so these are the gains at V_scale.
fh.V_scale = 18;          % [m/s] speed where s = 1                       ~ ArduPlane SCALING_SPEED
fh.gs_pow  = 2;           % [-]   elevator power grows with speed squared
fh.gs_min  = 0.5;         % [-]   limits on s (reached above ~25 m/s ...
fh.gs_max  = 2.0;         % [-]   ... and below ~13 m/s)

%% Simulation test inputs
fh.theta_step = deg2rad(5);  % [rad] pitch command step at t = 1 s
fh.t_dist     = 6;           % [s]   time of elevator disturbance (gust/trim error)
fh.de_dist    = deg2rad(2);  % [rad] disturbance size
fh.Tstop      = 12;          % [s]   simulation length

%% Margin requirements (SDR Block 1)
fh.PM_req = 45;   % [deg]
fh.GM_req = 6;    % [dB]

%% Battery - ME BOM: Turnigy 12000 mAh 6S 12C (24C 10 s burst), XT90, 1650 g, 183x77x58 mm
fh.batt_cells = 6;          % series cells (6S: 25.2 V full, 22.2 V nominal)
fh.batt_Ah    = 12.0;       % [Ah] capacity (~266 Wh)
fh.batt_R     = 0.025;      % [ohm] pack internal resistance (estimate, measure with a charger IR test)
fh.batt_mass  = 1.650;      % [kg] Turnigy spec (also in mass_items)
fh.soc_bp     = [0 0.05 0.1 0.2 0.3 0.4 0.5 0.6 0.7 0.8 0.9 1];                 % SOC breakpoints
fh.ocv_cell   = [3.27 3.61 3.69 3.73 3.77 3.79 3.82 3.87 3.92 3.98 4.06 4.2];   % [V] typical LiPo cell
fh.test_I     = 20;         % [A] constant test load
fh.soc_min    = 0.2;        % stop at 20% SOC to protect the pack

%% Propulsion - ME BOM (Nov 12)
fh.motor_kv   = 400;        % [rpm/V] Admiral GP10 5030-400Kv (4-8S, 60 A burst, 1180 W max, 396 g)
fh.prop_D_in  = 12;         % [in] APC 12x8E diameter
fh.prop_P_in  = 8;          % [in] pitch. No data yet for the 12x8.5 and 14x10 folding props on the BOM.
fh.esc_Imax   = 45;         % [A] ZTW Mantis G2 45A (55 A burst). Model draws ~19 A at full throttle with the 12x8E.

%% Power and endurance
%  Efficiencies are assumed until there is prop and motor test data.
fh.eta_prop   = 0.65;       % [-] propeller: shaft power -> thrust power
fh.eta_motor  = 0.82;       % [-] motor: electrical -> shaft power
fh.eta_esc    = 0.95;       % [-] ESC: battery -> motor
fh.P_avionics = 22.4;       % [W] typical avionics draw, ECE BOM "Power Budget" tab (peak ~75 W)
fh.batt_g_per_Ah = 137.5;   % [g/Ah] Turnigy 6S, for the battery size sweep

%  Mission profile. Each phase starts at mis_t and lasts until the next one starts.
fh.mis_t     = [0   60   2640];   % [s]   phase start: climb, cruise/survey, descend
fh.mis_V     = [16  18   16  ];   % [m/s] airspeed in each phase
fh.mis_climb = [2   0    -2  ];   % [m/s] climb rate (+ up). 2 m/s for 60 s = 120 m (~400 ft)
fh.mis_end   = 2700;              % [s]   land at 45 min. Set to Inf to fly until soc_min.

%% Flaps. Assumed: plain flaps on the inner 45% of the span, 25% chord, 40 deg down.
%  Textbook estimates (Raymer ch. 12) until AE has the real flap size and travel.
fh.flap        = 0;         % [-] 0 = up, 1 = fully down. Leave at 0; the landing check sets it.
fh.flap_dCL    = 0.50;      % [-] added CL at the same alpha, flaps fully down
fh.flap_dCLmax = 0.36;      % [-] extra maximum lift (stall speed drops from ~9.9 to ~8.7 m/s)
fh.flap_dCD    = 0.045;     % [-] added drag coefficient
fh.flap_dCm    = -0.05;     % [-] extra pitching moment (nose down)

%% Nonlinear model
%  Wing and tail incidence. fh.alpha0L and fh.Cm0 are computed from these below ("Incidence").
fh.i_w      = deg2rad(2);    % [rad] wing incidence (AE, Nov 27)
fh.i_t      = deg2rad(0);    % [rad] tail incidence (AE, Nov 27)
fh.alpha0_af = deg2rad(-4.3);% [rad] NACA 4412 zero-lift angle (XFOIL, Re 150k-400k)
fh.cm_ac    = -0.10;         % [-]   NACA 4412 pitching moment about its quarter chord (XFOIL: -0.103)
fh.CLmax       = 1.25;      % [-] wing CLmax (AE, Nov 17). About 90% of the XFOIL section value.
%  Stall shape, from the same XFOIL runs (see firehawk_eom_wind): the 4412 stalls gently.
fh.stall_p     = 10;            % [-]     how sharply lift rounds over into CLmax (10 matches XFOIL)
fh.stall_drop  = deg2rad(10);   % [rad]   lift is halfway to fully stalled this far past the stall angle
fh.stall_w     = deg2rad(1.5);   % [rad]   how gradual that fade is
fh.cd_sep      = 0.54;          % [1/rad] added drag per rad past the stall angle (XFOIL)
%  Propeller: APC 12x8E published data (PER3_12x8E.dat, 6000 rpm block).
%  J = V/(n*D) advance ratio, CT thrust coefficient, CP power coefficient.
fh.prop_J  = [0 0.0569 0.1138 0.1707 0.2276 0.2845 0.3414 0.3983 0.4552 0.5121 0.5690 0.6259 0.6828 0.7397 0.7966];
fh.prop_CT = [0.1084 0.1058 0.1027 0.0989 0.0943 0.0888 0.0823 0.0748 0.0663 0.0569 0.0467 0.0361 0.0252 0.0143 0.0036];
fh.prop_CP = [0.0422 0.0438 0.0452 0.0464 0.0473 0.0475 0.0471 0.0458 0.0435 0.0402 0.0359 0.0307 0.0248 0.0182 0.0112];
%  Motor: Admiral GP10 400Kv. R and I0 are not published, so these are assumed until a thrust-stand test.
fh.motor_R  = 0.060;        % [ohm] winding resistance
fh.motor_I0 = 1.0;          % [A]   no-load current
fh.J_rotor  = 3.5e-4;       % [kg*m^2] motor bell + prop inertia (estimate)
fh.V_bus    = 22.2;         % [V]   battery voltage seen by the ESC (6S nominal)

%% Place the CG at the target static margin, then build the linear model
fh.Iyy = 0.3;                                     % placeholder for the first pass (the neutral point does not depend on it)
[~, ~, a0] = firehawk_plant(fh);                  % first pass: find the neutral point
fh.x_cg = a0.x_np - fh.SM_target*a0.cbar;         % CG target [m from nose face]

%% Mass layout -> battery position and inertias
%  Built from the weights above and assumed part positions (no Onshape mass properties yet).
%  The battery is then moved to put the CG on target.
%  Rows: mass [kg], x from the nose [in], length [in], width [in], height above centerline [in].
mi  = [mass_items{:,2}];
lay = [ mi(1),                           fh.x_le_w/IN + 4.0, 10.0, fh.b_w/IN,  fh.z_wing/IN;   % wing (weight spread evenly along the span)
        mi(2),                           fh.fus_L/IN/2,      fh.fus_L/IN, 5.0, 0;              % fuselage shell
        mi(3),                           fh.fus_L/IN + 12.2, 24.4, 0,          0;              % tail boom
        0.75*mi(4),                      fh.x_le_t/IN + 3.0, 6.0,  fh.b_t/IN,  0;              % horizontal tail (3/4 of the tail weight)
        0.25*mi(4),                      fh.x_le_v/IN + 2.0, 4.0,  0,          4.0;            % vertical tail
        mi(6) + mi(8) + mi(9),           -1.0,               2.0,  0,          0;              % motor, prop and hub at the nose
        mi(7),                           3.0,                2.0,  0,          0;              % ESC
        sum(mi(11:22)) + mi(24) + mi(25), 10.0,              6.0,  3.0,        0;              % avionics bay (Pixhawk, Pi, camera, GPS, wiring)
        mi(23)*2/6,                      fh.x_le_w/IN + 7.0, 0,    26.0*sqrt(12)/sqrt(4), 3.0; % 2 flap servos, 13 in out each side
        mi(23)*2/6,                      fh.x_le_w/IN + 7.0, 0,    60.0*sqrt(12)/sqrt(4), 3.0; % 2 aileron servos, 30 in out each side
        mi(23)*2/6,                      20.0,               0,    0,          0 ];            % elevator and rudder servos, back of the fuselage
m_b   = mi(5) + mi(10);                                   % battery + its adapter
x_b   = (fh.mass*fh.x_cg/IN - sum(lay(:,1).*lay(:,2)))/m_b;     % [in] battery position that puts the CG on target
lay   = [lay; m_b, x_b, 7.5, 3.0, -1.0];                  % battery: about 7.5 in long, low in the fuselage
fh.x_batt = x_b*IN;                                       % [m] battery middle, back from the nose
z_cg  = sum(lay(:,1).*lay(:,5))/fh.mass;                  % [in] CG height above the fuselage centerline
dx = (lay(:,2) - fh.x_cg/IN)*IN;  dz = (lay(:,5) - z_cg)*IN;  Lx = lay(:,3)*IN;  Ly = lay(:,4)*IN;
fh.Iyy = sum(lay(:,1).*(dx.^2 + dz.^2 + Lx.^2/12));       % [kg*m^2] pitch inertia
fh.Ixx = sum(lay(:,1).*(dz.^2 + Ly.^2/12));               % [kg*m^2] roll inertia
fh.Izz = sum(lay(:,1).*(dx.^2 + Lx.^2/12 + Ly.^2/12));    % [kg*m^2] yaw inertia
if x_b - 3.75 < 0 || x_b + 3.75 > fh.fus_L/IN
    warning('firehawk_params:battery', 'The battery would have to sit at %.1f in from the nose to put the CG on target: outside the fuselage.', x_b);
end

[fh.A_sp, fh.B_sp, fh.aero] = firehawk_plant(fh);

%% Incidence -> zero-lift angle and Cm at zero lift
%    wing lift   ~ a_w*(alpha + i_w - alpha0_af)
%    tail angle  = alpha + i_t - downwash,   downwash = deps*(alpha + i_w - alpha0_af)
%  fh.alpha0L is the fuselage angle where wing + tail lift = 0. fh.Cm0 is the moment there.
a_   = fh.aero;  kt_ = fh.eta_t*a_.a_t*a_.St/a_.S;  dw_ = fh.i_w - fh.alpha0_af;
fh.alpha0L = -(a_.a_w*dw_ + kt_*(fh.i_t - a_.deps*dw_))/a_.CLa;       % [rad] fuselage angle of attack at zero lift
at0_       = fh.alpha0L*(1 - a_.deps) + fh.i_t - a_.deps*dw_;         % [rad] tail angle of attack at zero lift (negative, tail pushes down)
fh.Cm0     = fh.cm_ac - fh.eta_t*a_.VH*a_.a_t*at0_;                   % [-]   pitching moment at zero lift (+ = nose up)
clear a_ kt_ dw_ at0_ mi lay m_b x_b z_cg dx dz Lx Ly

%% Energy controller (TECS). Names follow ArduPlane's TECS_ parameters where one exists.
fh.tecs.Vmin   = 16;            % [m/s] min airspeed (1.6 x stall)                   ~ AIRSPEED_MIN
fh.tecs.Vmax   = 24;            % [m/s] fastest allowed airspeed (top speed ~26.6)  ~ ARSPD_FBW_MAX
fh.tecs.climb  = 2.0;           % [m/s] max climb rate we ask for (motor gives ~4.9) ~ TECS_CLMB_MAX
fh.tecs.sink   = 3.0;           % [m/s] max sink rate we ask for                    ~ TECS_SINK_MAX
fh.tecs.acc    = 1.0;           % [m/s^2] max airspeed change we ask for
fh.tecs.thmax  = deg2rad(15);   % [rad] pitch limits                                ~ TECS_PITCH_MAX
fh.tecs.thmin  = deg2rad(-15);  %                                                   ~ TECS_PITCH_MIN
fh.tecs.thrate = deg2rad(10);   % [rad/s] how fast the pitch demand may change
fh.tecs.kE     = 1/150;         % [throttle per (J/kg)/s] full throttle above trim adds ~150 W/kg at 18 m/s
fh.tecs.tauE   = 2.0;           % [s] total-energy time constant  (smaller = harder)  ~ TECS_TIME_CONST
fh.tecs.KtD    = 0.005;         % throttle damping                                  ~ TECS_THR_DAMP
fh.tecs.KtI    = 0.0005;        % throttle integrator                               ~ TECS_INTEG_GAIN
fh.tecs.iEmax  = 0.3;           % throttle integrator limit
fh.tecs.tauB   = 2.0;           % [s] energy-balance time constant
fh.tecs.KbD    = 0.5;           % pitch damping                                     ~ TECS_PTCH_DAMP
fh.tecs.KbI    = 0.05;          % pitch integrator
fh.tecs.iBmax  = deg2rad(5);    % [rad] pitch integrator limit
fh.tecs.lpf    = 0.2;           % [s] filter on measured acceleration
%  Test commands for FireHawk_TECS.slx (firehawk_tecs_check changes these per scenario)
fh.cmd_t    = 2;                % [s] when the new demands start
fh.cmd_h    = 20;               % [m] height demand after cmd_t (starts at 0)
fh.cmd_V    = 18;               % [m/s] airspeed demand after cmd_t (starts at fh.V)
fh.Tstop_tecs = 40;             % [s] simulation length

%% Airbrakes. Assumed: both ailerons raised 25 deg together (spoilerons).
%  Rough estimates, maybe 30-50% off. Stall speed goes up with them out.
fh.brake        = 0;        % [-] 0 = off, 1 = fully raised. Leave at 0 here.
fh.brake_dCL    = -0.30;    % [-] lift coefficient lost at the same angle of attack
fh.brake_dCLmax = -0.22;    % [-] maximum lift lost (stall speed rises from ~9.9 to ~10.9 m/s)
fh.brake_dCD    = 0.022;    % [-] extra drag coefficient
fh.brake_dCm    = 0.03;     % [-] extra pitching moment (nose up)

%% Landing: belly landing on grass, steady approach then flare
fh.land.V_factor = 1.3;            % [-]   approach speed = this x stall speed                 ~ TECS_LAND_ARSPD
fh.land.gust_add = 0.3;            % [-]   plus this x the wind speed as a gust margin
fh.land.sink_app = 0.8;            % [m/s] descent rate on approach
fh.land.h_flare  = [2.0 1.0 1.0 0.8];   % [m] flare height for [clean, flaps, airbrakes, both]
fh.land.t_flare  = 1.5;            % [s]   or when the ground is this many seconds away at the current sink rate ~ LAND_FLARE_SEC
fh.land.h_fl_max = 4.0;            % [m]   but never start the flare higher than this
fh.land.T_exp    = 1.5;            % [s]   flare sink-rate demand = sink_td + height/T_exp
fh.land.sink_td  = 0.3;            % [m/s] descent rate the flare aims for at touchdown        ~ TECS_LAND_SINK
fh.land.Kf_p     = deg2rad(6);     % [rad per m/s]   flare: nose-up pitch per m/s of sink above sink_td
fh.land.Kf_i     = deg2rad(4);     % [rad/s per m/s] flare: integral term on the same error
fh.land.th_rate  = deg2rad(8);     % [rad/s] fastest the flare may raise or lower the nose
fh.land.tau_hd   = 0.3;            % [s]   filter on the sink rate used by the flare
fh.land.a_margin = deg2rad(0);     % [rad] flare stops raising the nose this far below the stall angle
%  Ground effect (used when fh.ge_on = 1; see firehawk_eom_wind)
fh.ge_on  = 0;                               % 0 = off (every check except the landing one), 1 = on
fh.h_gnd  = 0;                               % [m] where the ground is on the model's height scale
fh.ge_zw  = fh.z_wing + fh.fus_h/2;          % [m] wing height above the belly (9 in)
fh.land.mu       = 0.5;            % [-]   sliding friction, belly on grass (estimate, 0.3 to 0.6)

%% Sensors and state estimation
%  Noise per 50 Hz sample. All estimates; replace with values from a real flight log.
fh.sens.gyro_noise  = deg2rad(0.3);   % [rad/s] pitch-rate gyro noise (mostly motor vibration)
fh.sens.gyro_bias   = deg2rad(0.5);   % [rad/s] gyro bias: a constant error the estimator has to find
fh.sens.accel_noise = 0.3;            % [m/s^2] accelerometer noise per axis (mostly vibration)
fh.sens.V_noise     = 0.3;            % [m/s]   airspeed sensor noise (MS5525 + pitot)
fh.sens.h_noise     = 0.15;           % [m]     barometer height noise
fh.sens.gps_noise   = 0.1;            % [m/s]   GPS velocity noise (2x the u-blox M10 spec)
fh.sens.gps_every   = 5;              % [samples] GPS updates every 5th autopilot step (10 Hz)
%  Estimator settings
fh.est.kp      = 0.5;                 % [1/s]   how fast pitch leans back toward the accelerometer (2 s)
fh.est.ki      = 0.05;                % [1/s^2] how fast it learns the gyro bias
fh.est.tau_a   = 0.5;                 % [s]     filter on the GPS acceleration and the accelerometer
fh.est.tau_V   = 0.3;                 % [s]     airspeed smoothing
fh.est.wn_h    = 4.0;                 % [rad/s] height / climb-rate filter bandwidth

%% Trim the nonlinear model at cruise: elevator, throttle, prop speed
fh.trim = firehawk_trim(fh, fh.V);
if ~fh.trim.ok
    warning('FireHawk:trim', 'Could not trim at %.1f m/s (throttle %.2f, elevator %.1f deg).', ...
            fh.V, fh.trim.thr, rad2deg(fh.trim.de));
end

%% Calm air and perfect sensors by default
%  firehawk_gust_setup replaces these. They are left alone if already set, because the
%  Simulink models re-run this file on every Run. To reset:  clear fh; firehawk_params
if ~isfield(fh, 'gust')
    fh.gust    = struct('t', [0; 1], 'dt', 1, 'Wx', [0; 0], 'Wh', [0; 0], 'Wxd', [0; 0], 'Whd', [0; 0], 'qg', [0; 0]);
    fh.sens_N  = zeros(1, 7);
    fh.sens_on = 0;
end

%% Roll/yaw linear model: states [sideslip; roll rate; yaw rate; bank], inputs [aileron; rudder]
[fh.A_lat, fh.B_lat, fh.lat] = firehawk_lat_plant(fh);

%% Power-model constants used by FireHawk_Power.slx (computed, don't edit)
%  Power to fly = parasite + induced + climb:
%     P_aero = P_par*V^3  +  P_ind/V  +  mg*climb
fh.k_ind     = 1/(pi*fh.e*fh.aero.AR);                                 % induced drag factor
fh.P_par     = 0.5*fh.rho*fh.aero.S*fh.CD0;                            % [W/(m/s)^3]
fh.P_ind     = 2*fh.k_ind*(fh.mass*9.81)^2/(fh.rho*fh.aero.S);         % [W*(m/s)]
fh.mg        = fh.mass*9.81;                                           % [N]
fh.eta_total = fh.eta_prop*fh.eta_motor*fh.eta_esc;                    % battery -> thrust power
