function b = up(q)
    % UP   Rotate the body thrust axis into the world frame.
    b = [2*(q(2,:).*q(4,:)+q(1,:).*q(3,:));
         2*(q(3,:).*q(4,:)-q(1,:).*q(2,:));
         1-2*(q(2,:).^2+q(3,:).^2)];
end
