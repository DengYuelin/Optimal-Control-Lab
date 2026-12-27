function d = difference(x,ref)
    % DIFFERENCE   Local 12-vector. Rotation error is log(Rref' * R).
    a = ref(4:7,:).*[1;-1;-1;-1];
    q = lab.quad.product(a,x(4:7,:));
    % At exactly pi either axis is valid. Break the tie deterministically.
    flip = q(1,:)<0;
    for k = find(q(1,:)==0)
        [~,i] = max(abs(q(:,k)));
        flip(k) = q(i,k)<0;
    end
    q(:,flip) = -q(:,flip);
    qVec = q(2:4,:);
    n = vecnorm(qVec);
    scale = 2*atan2(n,q(1,:))./max(n,eps);
    scale(n<1e-8) = 2;
    d = [x(1:3,:)-ref(1:3,:);qVec.*scale;x(8:13,:)-ref(8:13,:)];
end
