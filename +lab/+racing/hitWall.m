function hit = hitWall(x,p)
    % hitWall   Separating axes of the body rectangle and each occupied map cell.
    c = cos(x(3)); b = sin(x(3));
    centre = x(1:2)+p.lr*[c b];
    l = p.length/2; w = p.width/2; h = p.cell/2;
    dx = p.blocks(:,1)-centre(1);
    dy = p.blocks(:,2)-centre(2);
    near = abs(dx)<=l*abs(c)+w*abs(b)+h & abs(dy)<=l*abs(b)+w*abs(c)+h;
    hit = false;
    if any(near)
        pad = h*(abs(c)+abs(b));
        hit = any(abs(c*dx(near)+b*dy(near))<=l+pad & ...
                  abs(c*dy(near)-b*dx(near))<=w+pad);
    end
end
