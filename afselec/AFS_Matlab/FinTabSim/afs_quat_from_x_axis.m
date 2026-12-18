function q = afs_quat_from_x_axis(d)
%AFS_QUAT_FROM_X_AXIS Shortest rotation q = [w x y z] taking body +x to the inertial direction d.
x = [1; 0; 0];
d = d(:)/norm(d);
axis = cross(x, d);
s = norm(axis);
ang = atan2(s, dot(x, d));
if s < 1e-12
    q = [cos(ang/2); 0; 0; sin(ang/2)];   % identity, or 180 deg about z if d = -x
else
    q = [cos(ang/2); sin(ang/2)*axis/s];
end
end
