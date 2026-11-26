I = imread("TestYaw.png");
g = rgb2gray(I); 
BW = imbinarize(g);
stats = regionprops(BW,"Orientation","Centroid","MajorAxisLength","MinorAxisLength");
figure
imshow(I)
hold on
for k = 1:numel(stats)
    theta = deg2rad(stats(k).Orientation);
    vectorLength = stats(k).MajorAxisLength / 2;
    vectorLengthm = stats(k).MinorAxisLength / 2;
    quiver(stats(k).Centroid(1), stats(k).Centroid(2), ...
        vectorLength * cos(theta), -vectorLength * sin(theta), 0, ...
        "r", "LineWidth", 2, "MaxHeadSize", 2);
    quiver(stats(k).Centroid(1), stats(k).Centroid(2), ...
        vectorLengthm * cos(theta + pi / 2), ...
        -vectorLengthm * sin(theta + pi / 2), 0, ...
        "b", "LineWidth", 2, "MaxHeadSize", 2);
    text(stats(k).Centroid(1), stats(k).Centroid(2), ...
        sprintf("Orientation: %.2f°\nMajor Axis: %.2f\nMinor Axis: %.2f", ...
        stats(k).Orientation, stats(k).MajorAxisLength, stats(k).MinorAxisLength), ...
        "Color", "g", "FontSize", 10, "FontWeight", "bold", ...
        "VerticalAlignment", "bottom", "HorizontalAlignment", "left");
end
hold off

stats = regionprops(BW, "Centroid", "MinFeretProperties");
figure
imshow(I); hold on
for k = 1:numel(stats)
    a   = stats(k).MinFeretAngle;               % [graus], na imagem
    yaw = mod(a + 45, 90) - 45;                 % quadrado: repete-se a cada 90 graus
    th  = deg2rad(a);  c = stats(k).Centroid;  L = stats(k).MinFeretDiameter/2;
    quiver(c(1), c(2),  L*cos(th), -L*sin(th), 0, "r", "LineWidth", 2);
    quiver(c(1), c(2), -L*sin(th), -L*cos(th), 0, "b", "LineWidth", 2);
    text(c(1), c(2), sprintf("yaw: %.1f°", yaw), "Color", "g", ...
         "FontSize", 10, "FontWeight", "bold", "VerticalAlignment", "bottom");
end
hold off


