%% Introduction
% Tareq El Kajjyouy - Politecnico di Milano
close all
clear all
clc

%% Load the images

% Import the image (300 x 300)
img_300x300 = imread("/home/alessia/Desktop/AUTONOMOUS VEHICLES/3. Assignment/map_2_d.png");
% alpha represents the transparency 
% img represents the image

% Define the reduced version of the image (30 x 30)
img_30x30_bilinear = imresize(img_300x300, [30 30], 'bilinear'); % oppure 'bilinear' / 'bicubic' o nearest
img = imresize(img_300x300, [30 30], 'bicubic'); % oppure 'bilinear' / 'bicubic' o nearest
img_30x30_nearest = imresize(img_300x300, [30 30], 'nearest'); % oppure 'bilinear' / 'bicubic' o nearest

% figure('Name', 'Bilinear')
% image(img_30x30_bilinear);
% xlabel("x direction")
% ylabel("y direction")
% title("Bilinear")
figure('Name','Reduced map 30x30 (bicubic)')
image(gray_map(img, 7));
title("Reduced map 30x30 (bicubic)")
xlabel("x direction")
ylabel("y direction")
draw_grid(size(img, 1))
% figure('Name','Nearest')
% image(img_30x30_nearest);
% title("Nearest")
% xlabel("x direction")
% ylabel("y direction")
% After a careful analysis, through plotting all 3 graphs associated to
% each case, we decided to select the "bicubic" case, which will be called
% directly and only "img_30x30".

% We chose it since it shows an higher opacity, which is good in
% distinguishing free space from the obstacles; moreover, the proportions 
% are maintained with respect to the original image. Additionally, the
% starting and ending points are maintained.


%% We look for red and green pixels

% Define each layer of the tensor img_30x30
R_matrix_start_stop = img(:, :, 1);
G_matrix_start_stop = img(:, :, 2);
B_matrix_start_stop = img(:, :, 3);

% Define the values associated to start and finish (i.e. green and red)
% starting_position = R_matrix_start_stop == 227 & G_matrix_start_stop == 245 & B_matrix_start_stop == 232;
starting_position = (G_matrix_start_stop > R_matrix_start_stop + 7) & (G_matrix_start_stop > B_matrix_start_stop + 7);
finish_position = (R_matrix_start_stop > G_matrix_start_stop + 7) & (R_matrix_start_stop > B_matrix_start_stop + 7);
% finish_position = R_matrix_start_stop == 253 & G_matrix_start_stop == 226 & B_matrix_start_stop == 227;

% Define the position of start inside the matrices
R_matrix_start_stop(starting_position) = 255;
G_matrix_start_stop(starting_position) = 255;
B_matrix_start_stop(starting_position) = 255;

% Define the position of finish inside the matrices
R_matrix_start_stop(finish_position) = 255;
G_matrix_start_stop(finish_position) = 255;
B_matrix_start_stop(finish_position) = 255;

% Re-define img_30x30 without the position of start and finish (i.e. green
% and red)
img_start_stop(:, :, 1) = R_matrix_start_stop;
img_start_stop(:, :, 2) = G_matrix_start_stop; 
img_start_stop(:, :, 3) = B_matrix_start_stop;

% Plot the new figure (done just to verify if all is correct)
figure('Name','Plot without start and finish')
image(repmat(rgb2gray(img_start_stop), [1 1 3]));
title("Plot without start and finish")
xlabel("x direction")
ylabel("y direction")
draw_grid(size(img, 1))


%% Define all constraints with one unique color

free = R_matrix_start_stop == 255 & G_matrix_start_stop == 255 & B_matrix_start_stop == 255;

% The bicubic reduction mixes the borders of the obstacles and of the two
% dots with the white around them, so some cells without any obstacle come
% out non-white (thicker constraints and false obstacles near start/goal).
% We apply the same logic to the original 300x300 image to find the
% obstacle pixels (everything that is not white)
R_300 = img_300x300(:, :, 1);
G_300 = img_300x300(:, :, 2);
B_300 = img_300x300(:, :, 3);

% Start and finish (green and red) are not obstacles (same rule used above)
start_finish_300 = ((G_300 > R_300 + 7) & (G_300 > B_300 + 7)) | ((R_300 > G_300 + 7) & (R_300 > B_300 + 7));
obstacle_300 = ~(R_300 == 255 & G_300 == 255 & B_300 == 255) & ~start_finish_300;

cell_size = size(img_300x300, 1) / size(img, 1); % 10 pixels per cell

% Each star falls on a different spot of the 10 px grid, so taken cell by cell
% the stars (and their four tips) come out all different. We draw the same
% symmetric 12x12 star on each one, centred on the grid line nearest to the
% centre of the star found in the original image. It is the smallest identical
% shape that covers all three stars completely (no tip or corner is cut)
star_quarter = logical([0 0 0 0 0 1
                        0 0 0 0 0 1
                        0 0 0 0 1 1
                        0 0 0 0 1 1
                        0 0 1 1 1 1
                        1 1 1 1 1 1]); % top-left quarter of the star
star_cells = [star_quarter, fliplr(star_quarter); flipud(star_quarter), rot90(star_quarter, 2)];

stats = regionprops(obstacle_300, 'BoundingBox'); % one box for each star
free = true(size(img, 1), size(img, 2));
for k = 1:numel(stats)
    bb = stats(k).BoundingBox; % [left top width height] in pixels
    c_star = round((bb(1) - 0.5 + bb(3)/2) / cell_size); % centre (grid line)
    r_star = round((bb(2) - 0.5 + bb(4)/2) / cell_size);
    rows = r_star-5 : r_star+6;
    cols = c_star-5 : c_star+6;
    in_r = rows >= 1 & rows <= size(img, 1); % keep only the part inside the map
    in_c = cols >= 1 & cols <= size(img, 2); % (one star touches the border)
    free(rows(in_r), cols(in_c)) = free(rows(in_r), cols(in_c)) & ~star_cells(in_r, in_c);
end

% Define the position of finish inside the matrices
R_matrix_start_stop(free) = 255;
G_matrix_start_stop(free) = 255;
B_matrix_start_stop(free) = 255;

R_matrix_start_stop(~free) = 0;
G_matrix_start_stop(~free) = 0;
B_matrix_start_stop(~free) = 0;

% Re-define img_30x30 without the position of start and finish (i.e. green
% and red)
img_constraint(:, :, 1) = R_matrix_start_stop;
img_constraint(:, :, 2) = G_matrix_start_stop; 
img_constraint(:, :, 3) = B_matrix_start_stop;

% Plot the new figure (done just to verify if all is correct)
figure('Name','Map with new constraints')
image(img_constraint);
title("Map with new constraints")
xlabel("x direction")
ylabel("y direction")
draw_grid(size(img, 1))


%% Apply the Dijkstra algorithm (test the base case)
% Plot the dot map
BW = im2bw(img_constraint,0.95);

% initialize variables
G=-1*ones(size(BW,1)*size(BW,2)); % tree dependencies
dist=inf*ones(size(BW,1)*size(BW,2),1);
prec=inf*ones(size(BW,1)*size(BW,2),1); 
nodelist=-1*ones(size(BW,1)*size(BW,2),1); % to visit

% create edge matrix

for i=1:size(BW,1)
    for j=1:size(BW,2)
        if BW(i,j)==1 
            %%% itself
            G((i-1)*size(BW,1)+j,(i-1)*size(BW,1)+j)=0;

            %%% 4 directions
            if i+1 >0 && i+1<=size(BW,1) && BW(i+1,j)==1
                G((i-1)*size(BW,1)+j,(i+1-1)*size(BW,1)+j)=1;
            end
            if i-1 >0 && i-1<=size(BW,1) && BW(i-1,j)==1
                G((i-1)*size(BW,1)+j,(i-1-1)*size(BW,1)+j)=1;
            end
            if j+1 >0 && j+1<=size(BW,2) && BW(i,j+1)==1
                G((i-1)*size(BW,1)+j,(i-1)*size(BW,1)+j+1)=1;
            end
            if j-1 >0 && j-1<=size(BW,2) && BW(i,j-1)==1
                G((i-1)*size(BW,1)+j,(i-1)*size(BW,1)+j-1)=1;
            end
        end
    end
end


%%% initialize system:

[r_start, c_start] = find(starting_position, 1);
[r_finish, c_finish] = find(finish_position, 1);

start = (r_start-1)*size(BW,1) + c_start;
goal = (r_finish-1)*size(BW,1) + c_finish;


%%% visualize map start & goal (pcolor?)

figure('Name','Dijkstra - 4 connected')
ax = plot_map(BW);

plot(ax, c_start, r_start, 'sg', 'MarkerFaceColor', 'g')
plot(ax, c_finish, r_finish,'sr', 'MarkerFaceColor', 'r')
axis equal

%%%% Dijkstra %%%%%%%%%%%%%%%%%%%%
%%% initialize actual node = start

dist(start)=0; % initial distance
act_node=start;

[~,con_nodes]=find(G(act_node,:)>0); % def connected vertex
nodelist(con_nodes,1) = 1; % add to visit
nodelist(act_node,1)=0; % visited
%%% further steps

while any(nodelist(:,1)==1) && act_node~=goal
    i_con=length(con_nodes);
    while i_con>0 % avail & not visited
        if dist(con_nodes(i_con))>dist(act_node)+1 % if not measured or shorter
            dist(con_nodes(i_con))= dist(act_node)+1;% calc dist for the new node
            prec(con_nodes(i_con))=act_node;
        end
        i_con=i_con-1;
    end

    %%% plot run-time
    plot_runtime(ax,act_node,BW)

    %%% evaluate new candidate node & new neighbours
    [min_val,~]=min(dist(nodelist(:,1)==1));
    new_nodes=find(dist==min_val);
    tmp_i=1;
    while nodelist(new_nodes(tmp_i),1)~=1 
        tmp_i=tmp_i+1; % first best
    end    
    act_node=new_nodes(tmp_i); % new node
    nodelist(act_node,1)=0; % visited
    [~,con_nodes]=find(G(act_node,:)>0); % def connected vertex
    i_con=length(con_nodes);
    while i_con>0
        if nodelist(con_nodes(i_con),1) ~= 0 % if not visited
            nodelist(con_nodes(i_con),1) = 1; % add to visit
        end
        i_con=i_con-1;
    end
end


%%% shortest path
if dist(goal)<inf
    sol_id=goal;
    path=[];
    while(sol_id~=start)
        path=[sol_id path];
        sol_id=prec(sol_id);        
    end
    path=[sol_id path];
    %%% plot shortest path
    for i=1:length(path)
        dr_i=0;
        dr_j=path(i);
        while size(BW,1)<dr_j
            dr_i=dr_i+1;
            dr_j=dr_j-size(BW,1);
        end
        dr_i=(dr_i)+1;
        plot(ax,dr_j,dr_i,'o','Color',[0 0.45 0.74],'MarkerFaceColor',[0 0.45 0.74]);
    end
    plot_result(ax, path, BW, nodelist, c_start, r_start, c_finish, r_finish, 'Dijkstra - 4 connected')
else 
    disp('no solution found')
end


%% Apply Dijkstra with 8 connected
% Create the usual plot in terms of points (each point is a pixel)
BW = im2bw(img_constraint,0.95);


% Initialize variables
% Define a matrix composed of all "-1" of size 900 x 900  
% (tree dependencies)
G = -1 * ones(size(BW,1)*size(BW,2)) ; % tree dependencies
% G defines the number of nodes x number of nodes; The rows represent from
% where we start and columns represent the arrival node.

% Define C(q)
dist = inf * ones(size(BW,1)*size(BW,2),1);
% We consider the cost considering simply all the nodes, so it makes sense
% to not change the size in the 8 connected case

% Define the parenting (it shows the list of points to follow to go from
% the starting point to the final one.
% We define each possible parent which may be developed on our system.
% Why do we start with infinity? All parents which are more expensive
% remain infinity. We select it from Q
prec = inf*ones(size(BW,1)*size(BW,2),1);

% It is our Q (GetNext), i.e. the space from which we get the nodes that we
% still need to see.
nodelist = -1*ones(size(BW,1)*size(BW,2),1); % to visit
% -1 = obstacle
% 0  = free
% 1  = cost

% Create edge matrix (i.e. our G)

% For every y value
for i = 1:size(BW, 1)
    % For every x value
    for j = 1:size(BW, 2)
        % We deal with values in which we have "1" as they are the points
        % where it is free.
        if BW(i, j) == 1 
            G((i-1)*size(BW,1) + j, (i-1)*size(BW,1) + j) = 0; % Cost to move from the point to itself (G(k, k) = 0)

            % Orthogonal directions
            if i+1 > 0 && i+1 <= size(BW, 1) && BW(i+1, j) == 1
                G((i-1) * size(BW, 1) + j, (i+1-1) * size(BW, 1) + j) = 1;
            end
            if i-1 > 0 && i-1 <= size(BW, 1) && BW(i - 1,j) == 1
                G((i-1) * size(BW, 1) + j, (i-1-1) * size(BW, 1) + j) = 1;
            end
            if j+1 > 0 && j+1 <= size(BW,2) && BW(i,j + 1) == 1
                G((i-1) * size(BW, 1) + j, (i-1) * size(BW, 1) + j+1) = 1;
            end
            if j-1 > 0 && j-1 <= size(BW,2) && BW(i, j - 1) == 1
                G((i-1) * size(BW, 1) + j, (i-1) * size(BW, 1) + j-1) = 1;
            end
            % Diagonal movements
            % We put sqrt(2) for ONLY the diagonal terms as they have this cost
            % NOTE: All the vertices of the square must be free when we do
            % a movement, so that we have that near the constraint we can
            % do such movement. 
            % SO, WE NEED ALL NODES AROUND AS FREE. Therefore, for every
            % diagonal movement, we check if it is free (i.e. == 1)
            if i+1 > 0 && j+1 > 0 && i+1 <= size(BW, 1) && j+1 <= size(BW, 2) && BW(i+1, j+1) == 1 && BW(i, j+1) == 1 && BW(i+1, j) == 1
                G((i-1) * size(BW, 1) + j, (i+1-1) * size(BW, 1) + j + 1) = sqrt(2); 
            end
            if i+1 > 0 && j-1 > 0 && i+1 <= size(BW, 1) && j-1 <= size(BW, 2) && BW(i+1, j-1) == 1 && BW(i, j-1) == 1 && BW(i+1, j) == 1 
                G((i-1) * size(BW, 1) + j, (i+1-1) * size(BW, 1) + j - 1) = sqrt(2); 
            end
            if i-1 > 0 && j+1 > 0 && i-1 <= size(BW, 1) && j+1 <= size(BW, 2) && BW(i-1, j+1) == 1 && BW(i, j+1) == 1 && BW(i-1, j) == 1
                G((i-1) * size(BW, 1) + j, (i-1-1) * size(BW, 1) + j + 1) = sqrt(2);
            end
            if i-1 > 0 && j-1 > 0 && i-1 <= size(BW, 1) && j-1 <= size(BW, 2) && BW(i-1, j-1) == 1 && BW(i, j-1) == 1 && BW(i-1, j) == 1
                G((i-1) * size(BW, 1) + j, (i-1-1) * size(BW, 1) + j - 1) = sqrt(2); 
            % We only change the columns as the rows are the node
            % considered. The columns answer to the question: Is it
            % connected to the node considered?
            end
        end
    end
end


% Start the simulation


% Initialize the algorithm
[r_start, c_start] = find(starting_position, 1);
[r_finish, c_finish] = find(finish_position, 1);
start = (r_start-1)*size(BW,1) + c_start;
goal = (r_finish-1)*size(BW,1) + c_finish;


% Define maps for visualization 
figure("Name","Dijkstra - 8 connected")
ax = plot_map(BW);
plot(ax, c_start, r_start, 'sg', 'MarkerFaceColor', 'g')
plot(ax, c_finish, r_finish,'sr', 'MarkerFaceColor', 'r')
axis equal

% Apply Dijkstra 

% Initialize the first node (now, we deal with distances = costs)
dist(start) = 0; 
act_node = start;


[~,con_nodes] = find(G(act_node,:) > 0); % def connected vertex

% To be visited
nodelist(con_nodes,1) = 1; 

% Already visited
nodelist(act_node,1) = 0; 

% Iterate for every cycle until you reach the goal
while any(nodelist(:,1) == 1) && act_node ~= goal
    i_con = length(con_nodes);

    while i_con > 0 % avail & not visited
        if dist(con_nodes(i_con)) > dist(act_node) + G(act_node, con_nodes(i_con)) % if not measured or shorter
            dist(con_nodes(i_con)) = dist(act_node) + G(act_node, con_nodes(i_con));% calc dist for the new node
            prec(con_nodes(i_con)) = act_node;
        end
        i_con = i_con-1;
    end
% We stop as we find the goal. We continue up to infinity until we find a
% goal. This is why we use a while instead a for cycle
    %%% plot run-time
    plot_runtime(ax,act_node,BW)

    %%% evaluate new candidate node & new neighbours
    [min_val,~] = min(dist(nodelist(:,1)==1));
    new_nodes = find(dist == min_val);
    tmp_i = 1;
    while nodelist(new_nodes(tmp_i),1) ~= 1 
        tmp_i = tmp_i + 1; % first best
    end    
    act_node = new_nodes(tmp_i); % new node
    nodelist(act_node,1) = 0; % visited
    [~,con_nodes] = find(G(act_node,:)>0); % def connected vertex
    i_con = length(con_nodes);
    while i_con > 0
        if nodelist(con_nodes(i_con),1) ~= 0 % if not visited
            nodelist(con_nodes(i_con),1) = 1; % add to visit
        end
        i_con = i_con-1;
    end
end


%%% shortest path
if dist(goal) < inf
    sol_id = goal;
    path = [];
    while(sol_id ~= start)
        path = [sol_id path];
        sol_id = prec(sol_id);        
    end
    path = [sol_id path];
    %%% plot shortest path
    for i = 1:length(path)
        dr_i = 0;
        dr_j = path(i);
        while size(BW,1) < dr_j
            dr_i = dr_i+1;
            dr_j = dr_j-size(BW,1);
        end
        dr_i = (dr_i)+1;
        plot(ax,dr_j,dr_i,'o','Color',[0 0.45 0.74],'MarkerFaceColor',[0 0.45 0.74]);
    end
    plot_result(ax, path, BW, nodelist, c_start, r_start, c_finish, r_finish, 'Dijkstra - 8 connected')
else 
    disp('No solution found')
end


%% Apply A* algorithm (euclidean)
% Create the usual plot in terms of points (each point is a pixel)
BW = im2bw(img_constraint,0.95);


% Initialize variables
% Define a matrix composed of all "-1" of size 900 x 900  
% (tree dependencies)
G = -1 * ones(size(BW,1)*size(BW,2)) ; % tree dependencies
% G defines the number of nodes x number of nodes; The rows represent from
% where we start and columns represent the arrival node.

% Define C(q)
dist = inf * ones(size(BW,1)*size(BW,2),1);

% We consider the cost considering simply all the nodes, so it makes sense
% to not change the size in the 8 connected case

% Define the parenting (it shows the list of points to follow to go from
% the starting point to the final one.
% We define each possible parent which may be developed on our system.
% Why do we start with infinity? All parents which are more expensive
% remain infinity. We select it from Q
prec = inf*ones(size(BW,1)*size(BW,2),1);

% It is our Q (GetNext), i.e. the space from which we get the nodes that we
% still need to see.
nodelist = -1*ones(size(BW,1)*size(BW,2),1); % to visit
% -1 = obstacle
% 0  = free
% 1  = cost

% Create edge matrix (i.e. our G)

% For every y value
for i = 1:size(BW, 1)
    % For every x value
    for j = 1:size(BW, 2)
        % We deal with values in which we have "1" as they are the points
        % where it is free.
        if BW(i, j) == 1 
            G((i-1)*size(BW,1) + j, (i-1)*size(BW,1) + j) = 0; % Cost to move from the point to itself (G(k, k) = 0)

            % Orthogonal directions
            if i+1 > 0 && i+1 <= size(BW, 1) && BW(i+1, j) == 1
                G((i-1) * size(BW, 1) + j, (i+1-1) * size(BW, 1) + j) = 1;
            end
            if i-1 > 0 && i-1 <= size(BW, 1) && BW(i - 1,j) == 1
                G((i-1) * size(BW, 1) + j, (i-1-1) * size(BW, 1) + j) = 1;
            end
            if j+1 > 0 && j+1 <= size(BW,2) && BW(i,j + 1) == 1
                G((i-1) * size(BW, 1) + j, (i-1) * size(BW, 1) + j+1) = 1;
            end
            if j-1 > 0 && j-1 <= size(BW,2) && BW(i, j - 1) == 1
                G((i-1) * size(BW, 1) + j, (i-1) * size(BW, 1) + j-1) = 1;
            end
            % Diagonal movements
            % We put sqrt(2) for ONLY the diagonal terms as they have this cost
            % NOTE: All the vertices of the square must be free when we do
            % a movement, so that we have that near the constraint we can
            % do such movement. 
            % SO, WE NEED ALL NODES AROUND AS FREE. Therefore, for every
            % diagonal movement, we check if it is free (i.e. == 1)
            if i+1 > 0 && j+1 > 0 && i+1 <= size(BW, 1) && j+1 <= size(BW, 2) && BW(i+1, j+1) == 1 && BW(i, j+1) == 1 && BW(i+1, j) == 1
                G((i-1) * size(BW, 1) + j, (i+1-1) * size(BW, 1) + j + 1) = sqrt(2); 
            end
            if i+1 > 0 && j-1 > 0 && i+1 <= size(BW, 1) && j-1 <= size(BW, 2) && BW(i+1, j-1) == 1 && BW(i, j-1) == 1 && BW(i+1, j) == 1 
                G((i-1) * size(BW, 1) + j, (i+1-1) * size(BW, 1) + j - 1) = sqrt(2); 
            end
            if i-1 > 0 && j+1 > 0 && i-1 <= size(BW, 1) && j+1 <= size(BW, 2) && BW(i-1, j+1) == 1 && BW(i, j+1) == 1 && BW(i-1, j) == 1
                G((i-1) * size(BW, 1) + j, (i-1-1) * size(BW, 1) + j + 1) = sqrt(2);
            end
            if i-1 > 0 && j-1 > 0 && i-1 <= size(BW, 1) && j-1 <= size(BW, 2) && BW(i-1, j-1) == 1 && BW(i, j-1) == 1 && BW(i-1, j) == 1
                G((i-1) * size(BW, 1) + j, (i-1-1) * size(BW, 1) + j - 1) = sqrt(2); 
            % We only change the columns as the rows are the node
            % considered. The columns answer to the question: Is it
            % connected to the node considered?
            end
        end
    end
end

% Initialize the algorithm
[r_start, c_start] = find(starting_position, 1);
[r_finish, c_finish] = find(finish_position, 1);
start = (r_start-1)*size(BW,1) + c_start;
goal = (r_finish-1)*size(BW,1) + c_finish;


% Define maps for visualization 
figure("Name","A* - Euclidean")
ax = plot_map(BW);
plot(ax, c_start, r_start, 'sg', 'MarkerFaceColor', 'g')
plot(ax, c_finish, r_finish,'sr', 'MarkerFaceColor', 'r')
axis equal

% Apply A*
% Initialize the first node (now, we deal with distances = costs)
dist(start) = 0; 
act_node = start;


[~,con_nodes] = find(G(act_node,:) > 0); % def connected vertex

% To be visited
nodelist(con_nodes,1) = 1; 

% Already visited
nodelist(act_node,1) = 0; 

% Pre-compute the h matrix 
% Compute the pitagorean distance between where I am and the final
% destination
h = zeros(size(BW,1)*size(BW,2), 1);
for r = 1:size(BW, 1)
    for c = 1:size(BW, 2)
        node_idx = (r - 1)*size(BW, 1) + c;
        h(node_idx) = sqrt((c_finish - c)^2 + (r_finish - r)^2);
    end
end

while any(nodelist(:,1) == 1) && act_node ~= goal
    i_con = length(con_nodes);
    while i_con > 0 % avail & not visited
        if dist(con_nodes(i_con)) > dist(act_node) + G(act_node, con_nodes(i_con)) % if not measured or shorter
            dist(con_nodes(i_con)) = dist(act_node) + G(act_node, con_nodes(i_con)); % calc dist for the new node
            prec(con_nodes(i_con)) = act_node;
        end
        i_con = i_con-1;
    end
    % We stop as we find the goal. We continue up to infinity until we find a
    % goal. This is why we use a while instead a for cycle
    %%% plot run-time
    plot_runtime(ax,act_node,BW)

    f_cost = dist + h;

    %%% evaluate new candidate node & new neighbours
    [min_val,~] = min(f_cost(nodelist(:,1)==1));
    new_nodes = find(f_cost == min_val);
    tmp_i = 1;
    while nodelist(new_nodes(tmp_i),1) ~= 1 
        tmp_i = tmp_i + 1; % first best
    end    
    act_node = new_nodes(tmp_i); % new node
    nodelist(act_node,1) = 0; % visited
    [~,con_nodes] = find(G(act_node,:)>0); % def connected vertex
    i_con = length(con_nodes);
    while i_con > 0
        if nodelist(con_nodes(i_con),1) ~= 0 % if not visited
            nodelist(con_nodes(i_con),1) = 1; % add to visit
        end
        i_con = i_con-1;
    end
end


%%% shortest path
if f_cost(goal) < inf
    sol_id = goal;
    path = [];
    while(sol_id ~= start)
        path = [sol_id path];
        sol_id = prec(sol_id);        
    end
    path = [sol_id path];
    %%% plot shortest path
    for i = 1:length(path)
        dr_i = 0;
        dr_j = path(i);
        while size(BW,1) < dr_j
            dr_i = dr_i+1;
            dr_j = dr_j-size(BW,1);
        end
        dr_i = (dr_i)+1;
        plot(ax,dr_j,dr_i,'o','Color',[0 0.45 0.74],'MarkerFaceColor',[0 0.45 0.74]);
    end
    plot_result(ax, path, BW, nodelist, c_start, r_start, c_finish, r_finish, 'A* - Euclidean')
else 
    disp('No solution found')
end

%% Apply A* algorithm (Manhattan)
% Create the usual plot in terms of points (each point is a pixel)
BW = im2bw(img_constraint,0.95);


% Initialize variables
% Define a matrix composed of all "-1" of size 900 x 900  
% (tree dependencies)
G = -1 * ones(size(BW,1)*size(BW,2)) ; % tree dependencies
% G defines the number of nodes x number of nodes; The rows represent from
% where we start and columns represent the arrival node.

% Define C(q)
dist = inf * ones(size(BW,1)*size(BW,2),1);

% We consider the cost considering simply all the nodes, so it makes sense
% to not change the size in the 8 connected case

% Define the parenting (it shows the list of points to follow to go from
% the starting point to the final one.
% We define each possible parent which may be developed on our system.
% Why do we start with infinity? All parents which are more expensive
% remain infinity. We select it from Q
prec = inf*ones(size(BW,1)*size(BW,2),1);

% It is our Q (GetNext), i.e. the space from which we get the nodes that we
% still need to see.
nodelist = -1*ones(size(BW,1)*size(BW,2),1); % to visit
% -1 = obstacle
% 0  = free
% 1  = cost

% Create edge matrix (i.e. our G)

% For every y value
for i = 1:size(BW, 1)
    % For every x value
    for j = 1:size(BW, 2)
        % We deal with values in which we have "1" as they are the points
        % where it is free.
        if BW(i, j) == 1 
            G((i-1)*size(BW,1) + j, (i-1)*size(BW,1) + j) = 0; % Cost to move from the point to itself (G(k, k) = 0)

            % Orthogonal directions
            if i+1 > 0 && i+1 <= size(BW, 1) && BW(i+1, j) == 1
                G((i-1) * size(BW, 1) + j, (i+1-1) * size(BW, 1) + j) = 1;
            end
            if i-1 > 0 && i-1 <= size(BW, 1) && BW(i - 1,j) == 1
                G((i-1) * size(BW, 1) + j, (i-1-1) * size(BW, 1) + j) = 1;
            end
            if j+1 > 0 && j+1 <= size(BW,2) && BW(i,j + 1) == 1
                G((i-1) * size(BW, 1) + j, (i-1) * size(BW, 1) + j+1) = 1;
            end
            if j-1 > 0 && j-1 <= size(BW,2) && BW(i, j - 1) == 1
                G((i-1) * size(BW, 1) + j, (i-1) * size(BW, 1) + j-1) = 1;
            end
            % Diagonal movements
            % We put sqrt(2) for ONLY the diagonal terms as they have this cost
            % NOTE: All the vertices of the square must be free when we do
            % a movement, so that we have that near the constraint we can
            % do such movement. 
            % SO, WE NEED ALL NODES AROUND AS FREE. Therefore, for every
            % diagonal movement, we check if it is free (i.e. == 1)
            if i+1 > 0 && j+1 > 0 && i+1 <= size(BW, 1) && j+1 <= size(BW, 2) && BW(i+1, j+1) == 1 && BW(i, j+1) == 1 && BW(i+1, j) == 1
                G((i-1) * size(BW, 1) + j, (i+1-1) * size(BW, 1) + j + 1) = sqrt(2); 
            end
            if i+1 > 0 && j-1 > 0 && i+1 <= size(BW, 1) && j-1 <= size(BW, 2) && BW(i+1, j-1) == 1 && BW(i, j-1) == 1 && BW(i+1, j) == 1 
                G((i-1) * size(BW, 1) + j, (i+1-1) * size(BW, 1) + j - 1) = sqrt(2); 
            end
            if i-1 > 0 && j+1 > 0 && i-1 <= size(BW, 1) && j+1 <= size(BW, 2) && BW(i-1, j+1) == 1 && BW(i, j+1) == 1 && BW(i-1, j) == 1
                G((i-1) * size(BW, 1) + j, (i-1-1) * size(BW, 1) + j + 1) = sqrt(2);
            end
            if i-1 > 0 && j-1 > 0 && i-1 <= size(BW, 1) && j-1 <= size(BW, 2) && BW(i-1, j-1) == 1 && BW(i, j-1) == 1 && BW(i-1, j) == 1
                G((i-1) * size(BW, 1) + j, (i-1-1) * size(BW, 1) + j - 1) = sqrt(2); 
            % We only change the columns as the rows are the node
            % considered. The columns answer to the question: Is it
            % connected to the node considered?
            end
        end
    end
end

% Initialize the algorithm
[r_start, c_start] = find(starting_position, 1);
[r_finish, c_finish] = find(finish_position, 1);
start = (r_start-1)*size(BW,1) + c_start;
goal = (r_finish-1)*size(BW,1) + c_finish;


% Define maps for visualization 
figure("Name","A* - Manhattan")
ax = plot_map(BW);
plot(ax, c_start, r_start, 'sg', 'MarkerFaceColor', 'g')
plot(ax, c_finish, r_finish,'sr', 'MarkerFaceColor', 'r')
axis equal

% Apply A* with Manhattan
% Initialize the first node (now, we deal with distances = costs)
dist(start) = 0; 
act_node = start;


[~,con_nodes] = find(G(act_node,:) > 0); % def connected vertex

% To be visited
nodelist(con_nodes,1) = 1; 

% Already visited
nodelist(act_node,1) = 0; 

% Pre-compute the h matrix 
% Compute Manhattan dx + dy
h = zeros(size(BW,1)*size(BW,2), 1);
for r = 1:size(BW, 1)
    for c = 1:size(BW, 2)
        node_idx = (r - 1)*size(BW, 1) + c;
        h(node_idx) = abs(c_finish - c) + abs(r_finish - r); % dx = c_finish - c ; dy = r_finish -r
    end
end

while any(nodelist(:,1) == 1) && act_node ~= goal
    i_con = length(con_nodes);
    while i_con > 0 % avail & not visited
        if dist(con_nodes(i_con)) > dist(act_node) + G(act_node, con_nodes(i_con)) % if not measured or shorter
            dist(con_nodes(i_con)) = dist(act_node) + G(act_node, con_nodes(i_con)); % calc dist for the new node
            prec(con_nodes(i_con)) = act_node;
        end
        i_con = i_con-1;
    end
    % We stop as we find the goal. We continue up to infinity until we find a
    % goal. This is why we use a while instead a for cycle
    %%% plot run-time
    plot_runtime(ax,act_node,BW)

    f_cost = dist + h;

    %%% evaluate new candidate node & new neighbours
    [min_val,~] = min(f_cost(nodelist(:,1)==1));
    new_nodes = find(f_cost == min_val);
    tmp_i = 1;
    while nodelist(new_nodes(tmp_i),1) ~= 1 
        tmp_i = tmp_i + 1; % first best
    end    
    act_node = new_nodes(tmp_i); % new node
    nodelist(act_node,1) = 0; % visited
    [~,con_nodes] = find(G(act_node,:)>0); % def connected vertex
    i_con = length(con_nodes);
    while i_con > 0
        if nodelist(con_nodes(i_con),1) ~= 0 % if not visited
            nodelist(con_nodes(i_con),1) = 1; % add to visit
        end
        i_con = i_con-1;
    end
end


%%% shortest path
if f_cost(goal) < inf
    sol_id = goal;
    path = [];
    while(sol_id ~= start)
        path = [sol_id path];
        sol_id = prec(sol_id);        
    end
    path = [sol_id path];
    %%% plot shortest path
    for i = 1:length(path)
        dr_i = 0;
        dr_j = path(i);
        while size(BW,1) < dr_j
            dr_i = dr_i+1;
            dr_j = dr_j-size(BW,1);
        end
        dr_i = (dr_i)+1;
        plot(ax,dr_j,dr_i,'o','Color',[0 0.45 0.74],'MarkerFaceColor',[0 0.45 0.74]);
    end
    plot_result(ax, path, BW, nodelist, c_start, r_start, c_finish, r_finish, 'A* - Manhattan')
else 
    disp('No solution found')
end


%% Apply A* algorithm (Chebyshev)
% Create the usual plot in terms of points (each point is a pixel)
BW = im2bw(img_constraint,0.95);


% Initialize variables
% Define a matrix composed of all "-1" of size 900 x 900  
% (tree dependencies)
G = -1 * ones(size(BW,1)*size(BW,2)) ; % tree dependencies
% G defines the number of nodes x number of nodes; The rows represent from
% where we start and columns represent the arrival node.

% Define C(q)
dist = inf * ones(size(BW,1)*size(BW,2),1);

% We consider the cost considering simply all the nodes, so it makes sense
% to not change the size in the 8 connected case

% Define the parenting (it shows the list of points to follow to go from
% the starting point to the final one.
% We define each possible parent which may be developed on our system.
% Why do we start with infinity? All parents which are more expensive
% remain infinity. We select it from Q
prec = inf*ones(size(BW,1)*size(BW,2),1);

% It is our Q (GetNext), i.e. the space from which we get the nodes that we
% still need to see.
nodelist = -1*ones(size(BW,1)*size(BW,2),1); % to visit
% -1 = obstacle
% 0  = free
% 1  = cost

% Create edge matrix (i.e. our G)

% For every y value
for i = 1:size(BW, 1)
    % For every x value
    for j = 1:size(BW, 2)
        % We deal with values in which we have "1" as they are the points
        % where it is free.
        if BW(i, j) == 1 
            G((i-1)*size(BW,1) + j, (i-1)*size(BW,1) + j) = 0; % Cost to move from the point to itself (G(k, k) = 0)

            % Orthogonal directions
            if i+1 > 0 && i+1 <= size(BW, 1) && BW(i+1, j) == 1
                G((i-1) * size(BW, 1) + j, (i+1-1) * size(BW, 1) + j) = 1;
            end
            if i-1 > 0 && i-1 <= size(BW, 1) && BW(i - 1,j) == 1
                G((i-1) * size(BW, 1) + j, (i-1-1) * size(BW, 1) + j) = 1;
            end
            if j+1 > 0 && j+1 <= size(BW,2) && BW(i,j + 1) == 1
                G((i-1) * size(BW, 1) + j, (i-1) * size(BW, 1) + j+1) = 1;
            end
            if j-1 > 0 && j-1 <= size(BW,2) && BW(i, j - 1) == 1
                G((i-1) * size(BW, 1) + j, (i-1) * size(BW, 1) + j-1) = 1;
            end
            % Diagonal movements
            % We put sqrt(2) for ONLY the diagonal terms as they have this cost
            % NOTE: All the vertices of the square must be free when we do
            % a movement, so that we have that near the constraint we can
            % do such movement. 
            % SO, WE NEED ALL NODES AROUND AS FREE. Therefore, for every
            % diagonal movement, we check if it is free (i.e. == 1)
            if i+1 > 0 && j+1 > 0 && i+1 <= size(BW, 1) && j+1 <= size(BW, 2) && BW(i+1, j+1) == 1 && BW(i, j+1) == 1 && BW(i+1, j) == 1
                G((i-1) * size(BW, 1) + j, (i+1-1) * size(BW, 1) + j + 1) = sqrt(2); 
            end
            if i+1 > 0 && j-1 > 0 && i+1 <= size(BW, 1) && j-1 <= size(BW, 2) && BW(i+1, j-1) == 1 && BW(i, j-1) == 1 && BW(i+1, j) == 1 
                G((i-1) * size(BW, 1) + j, (i+1-1) * size(BW, 1) + j - 1) = sqrt(2); 
            end
            if i-1 > 0 && j+1 > 0 && i-1 <= size(BW, 1) && j+1 <= size(BW, 2) && BW(i-1, j+1) == 1 && BW(i, j+1) == 1 && BW(i-1, j) == 1
                G((i-1) * size(BW, 1) + j, (i-1-1) * size(BW, 1) + j + 1) = sqrt(2);
            end
            if i-1 > 0 && j-1 > 0 && i-1 <= size(BW, 1) && j-1 <= size(BW, 2) && BW(i-1, j-1) == 1 && BW(i, j-1) == 1 && BW(i-1, j) == 1
                G((i-1) * size(BW, 1) + j, (i-1-1) * size(BW, 1) + j - 1) = sqrt(2); 
            % We only change the columns as the rows are the node
            % considered. The columns answer to the question: Is it
            % connected to the node considered?
            end
        end
    end
end

% Initialize the algorithm
[r_start, c_start] = find(starting_position, 1);
[r_finish, c_finish] = find(finish_position, 1);
start = (r_start-1)*size(BW,1) + c_start;
goal = (r_finish-1)*size(BW,1) + c_finish;


% Define maps for visualization 
figure("Name","A* - Chebyshev")
ax = plot_map(BW);
plot(ax, c_start, r_start, 'sg', 'MarkerFaceColor', 'g')
plot(ax, c_finish, r_finish,'sr', 'MarkerFaceColor', 'r')
axis equal

% Apply A* Chebyshev
% Initialize the first node (now, we deal with distances = costs)
dist(start) = 0; 
act_node = start;


[~,con_nodes] = find(G(act_node,:) > 0); % def connected vertex

% To be visited
nodelist(con_nodes,1) = 1; 

% Already visited
nodelist(act_node,1) = 0; 

% Pre-compute the h matrix 
% Compute Chebischev (max(dx,dy))
h = zeros(size(BW,1)*size(BW,2), 1);
for r = 1:size(BW, 1)
    for c = 1:size(BW, 2)
        node_idx = (r - 1)*size(BW, 1) + c;
        h(node_idx) = max(abs(c_finish - c), abs(r_finish - r));
    end
end

while any(nodelist(:,1) == 1) && act_node ~= goal
    i_con = length(con_nodes);
    while i_con > 0 % avail & not visited
        if dist(con_nodes(i_con)) > dist(act_node) + G(act_node, con_nodes(i_con)) % if not measured or shorter
            dist(con_nodes(i_con)) = dist(act_node) + G(act_node, con_nodes(i_con)); % calc dist for the new node
            prec(con_nodes(i_con)) = act_node;
        end
        i_con = i_con-1;
    end
    % We stop as we find the goal. We continue up to infinity until we find a
    % goal. This is why we use a while instead a for cycle
    %%% plot run-time
    plot_runtime(ax,act_node,BW)

    f_cost = dist + h;

    %%% evaluate new candidate node & new neighbours
    [min_val,~] = min(f_cost(nodelist(:,1)==1));
    new_nodes = find(f_cost == min_val);
    tmp_i = 1;
    while nodelist(new_nodes(tmp_i),1) ~= 1 
        tmp_i = tmp_i + 1; % first best
    end    
    act_node = new_nodes(tmp_i); % new node
    nodelist(act_node,1) = 0; % visited
    [~,con_nodes] = find(G(act_node,:)>0); % def connected vertex
    i_con = length(con_nodes);
    while i_con > 0
        if nodelist(con_nodes(i_con),1) ~= 0 % if not visited
            nodelist(con_nodes(i_con),1) = 1; % add to visit
        end
        i_con = i_con-1;
    end
end


%%% shortest path
if f_cost(goal) < inf
    sol_id = goal;
    path = [];
    while(sol_id ~= start)
        path = [sol_id path];
        sol_id = prec(sol_id);        
    end
    path = [sol_id path];
    %%% plot shortest path
    for i = 1:length(path)
        dr_i = 0;
        dr_j = path(i);
        while size(BW,1) < dr_j
            dr_i = dr_i+1;
            dr_j = dr_j-size(BW,1);
        end
        dr_i = (dr_i)+1;
        plot(ax,dr_j,dr_i,'o','Color',[0 0.45 0.74],'MarkerFaceColor',[0 0.45 0.74]);
    end
    plot_result(ax, path, BW, nodelist, c_start, r_start, c_finish, r_finish, 'A* - Chebyshev')
else 
    disp('No solution found')
end

%% Apply A* algorithm (octile)
% Create the usual plot in terms of points (each point is a pixel)
BW = im2bw(img_constraint,0.95);


% Initialize variables
% Define a matrix composed of all "-1" of size 900 x 900  
% (tree dependencies)
G = -1 * ones(size(BW,1)*size(BW,2)) ; % tree dependencies
% G defines the number of nodes x number of nodes; The rows represent from
% where we start and columns represent the arrival node.

% Define C(q)
dist = inf * ones(size(BW,1)*size(BW,2),1);

% We consider the cost considering simply all the nodes, so it makes sense
% to not change the size in the 8 connected case

% Define the parenting (it shows the list of points to follow to go from
% the starting point to the final one.
% We define each possible parent which may be developed on our system.
% Why do we start with infinity? All parents which are more expensive
% remain infinity. We select it from Q
prec = inf*ones(size(BW,1)*size(BW,2),1);

% It is our Q (GetNext), i.e. the space from which we get the nodes that we
% still need to see.
nodelist = -1*ones(size(BW,1)*size(BW,2),1); % to visit
% -1 = obstacle
% 0  = free
% 1  = cost

% Create edge matrix (i.e. our G)

% For every y value
for i = 1:size(BW, 1)
    % For every x value
    for j = 1:size(BW, 2)
        % We deal with values in which we have "1" as they are the points
        % where it is free.
        if BW(i, j) == 1 
            G((i-1)*size(BW,1) + j, (i-1)*size(BW,1) + j) = 0; % Cost to move from the point to itself (G(k, k) = 0)

            % Orthogonal directions
            if i+1 > 0 && i+1 <= size(BW, 1) && BW(i+1, j) == 1
                G((i-1) * size(BW, 1) + j, (i+1-1) * size(BW, 1) + j) = 1;
            end
            if i-1 > 0 && i-1 <= size(BW, 1) && BW(i - 1,j) == 1
                G((i-1) * size(BW, 1) + j, (i-1-1) * size(BW, 1) + j) = 1;
            end
            if j+1 > 0 && j+1 <= size(BW,2) && BW(i,j + 1) == 1
                G((i-1) * size(BW, 1) + j, (i-1) * size(BW, 1) + j+1) = 1;
            end
            if j-1 > 0 && j-1 <= size(BW,2) && BW(i, j - 1) == 1
                G((i-1) * size(BW, 1) + j, (i-1) * size(BW, 1) + j-1) = 1;
            end
            % Diagonal movements
            % We put sqrt(2) for ONLY the diagonal terms as they have this cost
            % NOTE: All the vertices of the square must be free when we do
            % a movement, so that we have that near the constraint we can
            % do such movement. 
            % SO, WE NEED ALL NODES AROUND AS FREE. Therefore, for every
            % diagonal movement, we check if it is free (i.e. == 1)
            if i+1 > 0 && j+1 > 0 && i+1 <= size(BW, 1) && j+1 <= size(BW, 2) && BW(i+1, j+1) == 1 && BW(i, j+1) == 1 && BW(i+1, j) == 1
                G((i-1) * size(BW, 1) + j, (i+1-1) * size(BW, 1) + j + 1) = sqrt(2); 
            end
            if i+1 > 0 && j-1 > 0 && i+1 <= size(BW, 1) && j-1 <= size(BW, 2) && BW(i+1, j-1) == 1 && BW(i, j-1) == 1 && BW(i+1, j) == 1 
                G((i-1) * size(BW, 1) + j, (i+1-1) * size(BW, 1) + j - 1) = sqrt(2); 
            end
            if i-1 > 0 && j+1 > 0 && i-1 <= size(BW, 1) && j+1 <= size(BW, 2) && BW(i-1, j+1) == 1 && BW(i, j+1) == 1 && BW(i-1, j) == 1
                G((i-1) * size(BW, 1) + j, (i-1-1) * size(BW, 1) + j + 1) = sqrt(2);
            end
            if i-1 > 0 && j-1 > 0 && i-1 <= size(BW, 1) && j-1 <= size(BW, 2) && BW(i-1, j-1) == 1 && BW(i, j-1) == 1 && BW(i-1, j) == 1
                G((i-1) * size(BW, 1) + j, (i-1-1) * size(BW, 1) + j - 1) = sqrt(2); 
            % We only change the columns as the rows are the node
            % considered. The columns answer to the question: Is it
            % connected to the node considered?
            end
        end
    end
end

% Initialize the algorithm
[r_start, c_start] = find(starting_position, 1);
[r_finish, c_finish] = find(finish_position, 1);
start = (r_start-1)*size(BW,1) + c_start;
goal = (r_finish-1)*size(BW,1) + c_finish;


% Define maps for visualization 
figure("Name","A* - Octile")
ax = plot_map(BW);
plot(ax, c_start, r_start, 'sg', 'MarkerFaceColor', 'g')
plot(ax, c_finish, r_finish,'sr', 'MarkerFaceColor', 'r')
axis equal

% Apply A* octile
% Initialize the first node (now, we deal with distances = costs)
dist(start) = 0; 
act_node = start;


[~,con_nodes] = find(G(act_node,:) > 0); % def connected vertex

% To be visited
nodelist(con_nodes,1) = 1; 

% Already visited
nodelist(act_node,1) = 0; 

% Pre-compute the h matrix 
% Compute Octile

h = zeros(size(BW,1)*size(BW,2), 1);
for r = 1:size(BW, 1)
    for c = 1:size(BW, 2)
        node_idx = (r - 1)*size(BW, 1) + c;
        h(node_idx) = max(abs(c_finish - c), abs(r_finish - r)) + (sqrt(2)-1) * min(abs(c_finish - c), abs(r_finish - r));
    end
end

while any(nodelist(:,1) == 1) && act_node ~= goal
    i_con = length(con_nodes);
    while i_con > 0 % avail & not visited
        if dist(con_nodes(i_con)) > dist(act_node) + G(act_node, con_nodes(i_con)) % if not measured or shorter
            dist(con_nodes(i_con)) = dist(act_node) + G(act_node, con_nodes(i_con)); % calc dist for the new node
            prec(con_nodes(i_con)) = act_node;
        end
        i_con = i_con-1;
    end
    % We stop as we find the goal. We continue up to infinity until we find a
    % goal. This is why we use a while instead a for cycle
    %%% plot run-time
    plot_runtime(ax,act_node,BW)

    f_cost = dist + h;

    %%% evaluate new candidate node & new neighbours
    [min_val,~] = min(f_cost(nodelist(:,1)==1));
    new_nodes = find(f_cost == min_val);
    tmp_i = 1;
    while nodelist(new_nodes(tmp_i),1) ~= 1 
        tmp_i = tmp_i + 1; % first best
    end    
    act_node = new_nodes(tmp_i); % new node
    nodelist(act_node,1) = 0; % visited
    [~,con_nodes] = find(G(act_node,:)>0); % def connected vertex
    i_con = length(con_nodes);
    while i_con > 0
        if nodelist(con_nodes(i_con),1) ~= 0 % if not visited
            nodelist(con_nodes(i_con),1) = 1; % add to visit
        end
        i_con = i_con-1;
    end
end


%%% shortest path
if f_cost(goal) < inf
    sol_id = goal;
    path = [];
    while(sol_id ~= start)
        path = [sol_id path];
        sol_id = prec(sol_id);        
    end
    path = [sol_id path];
    %%% plot shortest path
    for i = 1:length(path)
        dr_i = 0;
        dr_j = path(i);
        while size(BW,1) < dr_j
            dr_i = dr_i+1;
            dr_j = dr_j-size(BW,1);
        end
        dr_i = (dr_i)+1;
        plot(ax,dr_j,dr_i,'o','Color',[0 0.45 0.74],'MarkerFaceColor',[0 0.45 0.74]);
    end
    plot_result(ax, path, BW, nodelist, c_start, r_start, c_finish, r_finish, 'A* - Octile')
else 
    disp('No solution found')
end



%% Apply A* algorithm (octile)
% Define the epsilon for the weighted A*
epsilon = [1.5, 2, 3];

% Create the usual plot in terms of points (each point is a pixel)
BW = im2bw(img_constraint,0.95);

% Initialize the algorithm
[r_start, c_start] = find(starting_position, 1);
[r_finish, c_finish] = find(finish_position, 1);
start = (r_start-1)*size(BW,1) + c_start;
goal = (r_finish-1)*size(BW,1) + c_finish;

% Pre-compute the h matrix (Octile distance)
h = zeros(size(BW,1)*size(BW,2), 1);
for r = 1:size(BW, 1)
    for c = 1:size(BW, 2)
        node_idx = (r - 1)*size(BW, 1) + c;
        dx = abs(c_finish - c);
        dy = abs(r_finish - r);
        h(node_idx) = max(dx, dy) + (sqrt(2)-1) * min(dx, dy);
    end
end

% Create edge matrix (i.e. our G)
G = -1 * ones(size(BW,1)*size(BW,2));
for i = 1:size(BW, 1)
    for j = 1:size(BW, 2)
        if BW(i, j) == 1 
            G((i-1)*size(BW,1) + j, (i-1)*size(BW,1) + j) = 0;

            % Orthogonal directions
            if i+1 <= size(BW, 1) && BW(i+1, j) == 1
                G((i-1) * size(BW, 1) + j, (i+1-1) * size(BW, 1) + j) = 1;
            end
            if i-1 > 0 && BW(i - 1,j) == 1
                G((i-1) * size(BW, 1) + j, (i-1-1) * size(BW, 1) + j) = 1;
            end
            if j+1 <= size(BW,2) && BW(i,j + 1) == 1
                G((i-1) * size(BW, 1) + j, (i-1) * size(BW, 1) + j+1) = 1;
            end
            if j-1 > 0 && BW(i, j - 1) == 1
                G((i-1) * size(BW, 1) + j, (i-1) * size(BW, 1) + j-1) = 1;
            end

            % Diagonal movements
            if i+1 <= size(BW, 1) && j+1 <= size(BW, 2) && BW(i+1, j+1) == 1 && BW(i, j+1) == 1 && BW(i+1, j) == 1
                G((i-1) * size(BW, 1) + j, (i+1-1) * size(BW, 1) + j + 1) = sqrt(2); 
            end
            if i+1 <= size(BW, 1) && j-1 > 0 && BW(i+1, j-1) == 1 && BW(i, j-1) == 1 && BW(i+1, j) == 1 
                G((i-1) * size(BW, 1) + j, (i+1-1) * size(BW, 1) + j - 1) = sqrt(2); 
            end
            if i-1 > 0 && j+1 <= size(BW, 2) && BW(i-1, j+1) == 1 && BW(i, j+1) == 1 && BW(i-1, j) == 1
                G((i-1) * size(BW, 1) + j, (i-1-1) * size(BW, 1) + j + 1) = sqrt(2);
            end
            if i-1 > 0 && j-1 > 0 && BW(i-1, j-1) == 1 && BW(i, j-1) == 1 && BW(i-1, j) == 1
                G((i-1) * size(BW, 1) + j, (i-1-1) * size(BW, 1) + j - 1) = sqrt(2); 
            end
        end
    end
end

for z = 1:length(epsilon)
    dist = inf * ones(size(BW,1)*size(BW,2),1);
    prec = inf * ones(size(BW,1)*size(BW,2),1);
    nodelist = -1 * ones(size(BW,1)*size(BW,2),1);

    figure("Name", sprintf("Weighted A* - Octile (epsilon = %.1f)", epsilon(z)))
    ax = plot_map(BW);
    plot(ax, c_start, r_start, 'sg', 'MarkerFaceColor', 'g')
    plot(ax, c_finish, r_finish,'sr', 'MarkerFaceColor', 'r')
    axis equal

    dist(start) = 0; 
    act_node = start;
    [~,con_nodes] = find(G(act_node,:) > 0);
    nodelist(con_nodes,1) = 1; 
    nodelist(act_node,1) = 0; 

    while any(nodelist(:,1) == 1) && act_node ~= goal
        i_con = length(con_nodes);
        while i_con > 0
            if dist(con_nodes(i_con)) > dist(act_node) + G(act_node, con_nodes(i_con))
                dist(con_nodes(i_con)) = dist(act_node) + G(act_node, con_nodes(i_con));
                prec(con_nodes(i_con)) = act_node;
            end
            i_con = i_con-1;
        end

        plot_runtime(ax,act_node,BW)

        f_cost = dist + epsilon(z) * h;

        [min_val,~] = min(f_cost(nodelist(:,1)==1));
        new_nodes = find(f_cost == min_val);
        tmp_i = 1;
        while nodelist(new_nodes(tmp_i),1) ~= 1 
            tmp_i = tmp_i + 1;
        end    
        act_node = new_nodes(tmp_i);
        nodelist(act_node,1) = 0;
        [~,con_nodes] = find(G(act_node,:)>0);
        i_con = length(con_nodes);
        while i_con > 0
            if nodelist(con_nodes(i_con),1) ~= 0
                nodelist(con_nodes(i_con),1) = 1;
            end
            i_con = i_con-1;
        end
    end

    %%% shortest path
    if dist(goal) < inf
        sol_id = goal;
        path = [];
        while(sol_id ~= start)
            path = [sol_id path];
            sol_id = prec(sol_id);        
        end
        path = [sol_id path];
        for i = 1:length(path)
            dr_i = 0;
            dr_j = path(i);
            while size(BW,1) < dr_j
                dr_i = dr_i+1;
                dr_j = dr_j-size(BW,1);
            end
            dr_i = (dr_i)+1;
            plot(ax,dr_j,dr_i,'o','Color',[0 0.45 0.74],'MarkerFaceColor',[0 0.45 0.74]);
        end
        plot_result(ax, path, BW, nodelist, c_start, r_start, c_finish, r_finish, sprintf('Weighted A* - Octile (epsilon = %.1f)', epsilon(z)))
    else 
        disp('No solution found')
    end
end


%% Plot functions
function draw_grid(n)
    % Common style of all the maps: square cells, cell grid, readable axes
    hold on
    axis image
    edges = 0.5 : 1 : n + 0.5;
    limits = repmat([0.5; n + 0.5], 1, numel(edges));
    plot([edges; edges], limits, 'Color', [0.8 0.8 0.8], 'HandleVisibility', 'off')
    plot(limits, [edges; edges], 'Color', [0.8 0.8 0.8], 'HandleVisibility', 'off')
    set(gcf, 'Color', 'w')
    set(gca, 'XTick', [1 5:5:n], 'YTick', [1 5:5:n], 'XColor', 'k', 'YColor', 'k', 'FontSize', 11, 'Layer', 'top', 'Box', 'on')
    set(get(gca, 'Title'), 'Color', 'k', 'FontSize', 13)
end

function shown = gray_map(img, threshold)
    R = img(:, :, 1);
    G = img(:, :, 2);
    B = img(:, :, 3);
    dots = (G > R + threshold & G > B + threshold) | (R > G + threshold & R > B + threshold);
    dots = repmat(dots, [1 1 3]);
    shown = repmat(rgb2gray(img), [1 1 3]);
    shown(dots) = img(dots);
end

function ax = plot_map(BW)
    % Black and white map in the current figure
    image(repmat(uint8(255 * BW), [1 1 3]))
    draw_grid(size(BW, 1))
    xlabel("x direction")
    ylabel("y direction")
    title(get(gcf, 'Name'), 'Color', 'k', 'FontSize', 13)
    ax = gca;
end

function plot_runtime(ax, act_node, BW)
    % Colour the cell of the node that is being expanded
    n = size(BW, 1); % node index = (row-1)*n + column
    r = floor((act_node - 1) / n) + 1;
    c = act_node - (r - 1) * n;
    patch(ax, c + [-0.5 0.5 0.5 -0.5], r + [-0.5 -0.5 0.5 0.5], [0.70 0.87 0.95], 'EdgeColor', [0.8 0.8 0.8])
    drawnow limitrate
end

function plot_result(ax, path, BW, nodelist, c_start, r_start, c_finish, r_finish, name)
    % Path line, start and goal on top, legend and main numbers in the title
    n = size(BW, 1);
    r_path = floor((path - 1) / n) + 1;
    c_path = path - (r_path - 1) * n;
    plot(ax, c_path, r_path, '-', 'Color', [0 0.45 0.74], 'LineWidth', 2.5)
    h_start = plot(ax, c_start, r_start, 'sg', 'MarkerFaceColor', 'g', 'MarkerSize', 12);
    h_finish = plot(ax, c_finish, r_finish, 'sr', 'MarkerFaceColor', 'r', 'MarkerSize', 12);
    h_explored = plot(ax, nan, nan, 's', 'MarkerFaceColor', [0.70 0.87 0.95], 'MarkerEdgeColor', [0.8 0.8 0.8], 'MarkerSize', 12);
    h_path = plot(ax, nan, nan, '-o', 'Color', [0 0.45 0.74], 'MarkerFaceColor', [0 0.45 0.74], 'LineWidth', 2.5);
    legend(ax, [h_start h_finish h_explored h_path], {'Start', 'Goal', 'Explored nodes', 'Path found'}, ...
        'Location', 'southoutside', 'Orientation', 'horizontal', 'Color', 'w', 'TextColor', 'k')
    path_cost = sum(hypot(diff(c_path), diff(r_path)));
    title(ax, {name, sprintf('Path cost = %.2f   |   Explored nodes = %d', path_cost, nnz(nodelist == 0))}, 'Color', 'k', 'FontSize', 13)
end


%% Save figures
folder = 'figures_map_2';
if ~exist(folder, 'dir')
    mkdir(folder)
end
figs = findobj(groot, 'Type', 'figure');
for k = 1:numel(figs)
    name = get(get(findobj(figs(k), 'Type', 'axes'), 'Title'), 'String');
    if iscell(name)
        name = name{1};
    end
    name = strrep(char(name), '*', 'star');
    exportgraphics(figs(k), fullfile(folder, [name '.png']), 'Resolution', 300);
end
