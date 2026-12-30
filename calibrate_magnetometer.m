T = readtable("mag_cal/mag_calibrate.csv");     % use the full path to your file
m = [T.x, -T.y, -T.z];                  % flip y and z to match accel/gyro

% remove sudden jumps (corrupted readings)
jump = [0; vecnorm(diff(m), 2, 2)];
m(jump > 15, :) = [];

[A, b, M] = magcal(m);                  % b = offset, A = W, M = field strength
mc = (m - b) * A;                       % calibrated readings

strength = vecnorm(mc, 2, 2);
err = 100 * rms(strength/M - 1)         % percent

scatter3(m(:,1), m(:,2), m(:,3), 4, 'r'); hold on
scatter3(mc(:,1), mc(:,2), mc(:,3), 4, 'b'); axis equal
xlabel("mx"), ylabel("my"), zlabel("mz")