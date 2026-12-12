function LT = firehawk_sitl_lat_table(fh)
%FIREHAWK_SITL_LAT_TABLE  Roll/yaw model at a range of airspeeds, for firehawk_sitl_step.
%   LT.V [m/s], LT.A(:,:,k), LT.B(:,:,k) = firehawk_lat_plant at LT.V(k)
LT.V = 8:2:28;
LT.A = zeros(4, 4, numel(LT.V));  LT.B = zeros(4, 2, numel(LT.V));
for k = 1:numel(LT.V)
    f = fh;  f.V = LT.V(k);
    [LT.A(:,:,k), LT.B(:,:,k)] = firehawk_lat_plant(f);
end
end
