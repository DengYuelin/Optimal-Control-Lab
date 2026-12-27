function q = product(a,b)
    % PRODUCT   Scalar-first Hamilton product, one quaternion per column.
    av = a(2:4,:);
    bv = b(2:4,:);
    v = [av(2,:).*bv(3,:)-av(3,:).*bv(2,:);
         av(3,:).*bv(1,:)-av(1,:).*bv(3,:);
         av(1,:).*bv(2,:)-av(2,:).*bv(1,:)];
    q = [a(1,:).*b(1,:)-sum(av.*bv,1);
         av.*b(1,:)+bv.*a(1,:)+v];
end
