function H = rst_pose_to_Trans(q_rst)
    q = q_rst(1:4);
    q = q/norm(q);
    H = RpToTrans(quat2rotm(q),q_rst(5:7)');
end