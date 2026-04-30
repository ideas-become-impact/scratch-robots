function turnAngle(direction, d)
% Turn robot in place by d degrees
% direction: 1 = left, -1 = right

wb = 0.24; % wheel base (meters)

d_rad = deg2rad(d);

omega_mag = pi/2;
omega = direction * omega_mag;

vr = (omega * wb) / 2;
vl = -vr;

turn_time = abs(d_rad / omega_mag);

tic;
while toc < turn_time
    neatov3.setVelocities(vl, vr);
    neatov3.receive();
end

neatov3.setVelocities(0, 0);
neatov3.receive();
end