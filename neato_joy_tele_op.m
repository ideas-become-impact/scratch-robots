% This function allows the Neato to be controlled by a USB joystick
% It internally handles connecting to a Neato, monitors sensors, and
% disconnecting

% INPUTS:
% IP_str: a string containing the IP address of the neato
%    example: '192.168.16.144'
% drivetime: an int indicating drive time in seconds

% OUTPUTS:
% recorded_data: N x 5 matrix of the recorded encoder/velocity data
% recorded_data(k,:) = [t, le, re, lv, rv], where
%    t: time the data point was collected
%    le: left wheel encoder value (in meters)
%    re: right wheel encoder value (in meters)
%    lv: left wheel COMMANDED velocity (in meters/second)
%    rv: right wheel COMMANDED velocity (in meters/second)

% Use from Command Terminal:
%     recorded_data = neato_joy_tele_op('192.168.16.160', 30)
% This connects to the Neato at address 192.168.16.160 and 
% allows the vehicle to drive 30 seconds. It saves data 
% to a structure named "recorded_data"

function recorded_data = neato_joy_tele_op(IP_str,drivetime)
    % connect to a joystick
    joy = vrjoystick(1);

    close all;
    
    % create the data structure for logging measurements
    max_points=10*drivetime;
    recorded_data=zeros(max_points,5);
    iter=0;
    vl = 0;
    vr = 0;

    % connect to the Neato
    neatov3.connect(IP_str);
    disp('you may use controller now');
    
    % initialize time
    tic;
    s=toc;
    
    % drive the Neato for the specified duration
    while s<drivetime
        sensors = neatov3.receive();
        if length(sensors.encoders)>=2
            s=toc; % s updates as the time since you started
            iter=iter+1;
            if iter<=max_points
                recorded_data(iter,:)=[s,sensors.encoders(1),sensors.encoders(2),vl,vr];
            end 
        end
        [vl,vr] = controller_to_velocities(joy);
        neatov3.setVelocities(vl, vr);
    end
    
    % stop the Neato and disconnect
    neatov3.setVelocities(0, 0);
    pause(.2)
    neatov3.disconnect();
    
    % clean-up the data structure
    recorded_data=recorded_data(1:iter,:);
end

% This function converts the joystick values to valid velocity commands
function [vl,vr] = controller_to_velocities(joy)
    deadband_val = .015;
    v_max = .3;
    v_min = -v_max;

    controller_input = read(joy);

    horizontal_axis = controller_input(1);
    vertical_axis = -controller_input(2);


    if abs(horizontal_axis)<deadband_val
        horizontal_axis = 0;
    end

    if abs(vertical_axis)<deadband_val
        vertical_axis = 0;
    end

    vl = .15*(vertical_axis+.6*horizontal_axis);
    vr = .15*(vertical_axis-.6*horizontal_axis);

    vl = min(max(v_min,vl),v_max);
    vr = min(max(v_min,vr),v_max);
end