function moveStraight(v, t)
% Move robot straight for time t at velocity v

tic;
while toc < t
    neatov3.setVelocities(v, v);
    neatov3.receive();
end

neatov3.setVelocities(0, 0);
neatov3.receive();
end