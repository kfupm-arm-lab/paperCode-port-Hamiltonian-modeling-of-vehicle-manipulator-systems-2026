function q_rst = Trans_to_rst_pose(H)
    [R,xi] = TransToRp(H);
    q_rst = [rotm2quat(R),xi'];
end