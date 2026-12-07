import matplotlib.pyplot as plt
import pandas as pd

file = open("coordinates.csv", "r")

ball_x = []
ball_y = []
racket_x = []
racket_y = []
replay_bool = []
player_x = []
player_y = []

file.readline()

while True:
    line = file.readline()
    if line == "":
        break
    ball_x.append(line.split(", ")[4])
    ball_y.append(line.split(", ")[5])
    racket_x.append(line.split(", ")[2])
    racket_y.append(line.split(", ")[3])
    replay_bool.append(line.split(", ")[6])
    player_x.append(line.split(", ")[0])
    player_y.append(line.split(", ")[1])

ball_x = [0 if x == "None" else x for x in ball_x]
ball_x = [float(x) for x in ball_x]

ball_y = [0 if x == "None" else x for x in ball_y]
ball_y = [-float(x) for x in ball_y]

racket_x = [0 if x == "None" else x for x in racket_x]
racket_x = [float(x) for x in racket_x]

racket_y = [0 if x == "None" else x for x in racket_y]
racket_y = [float(x) for x in racket_y]

player_y = [0 if x == "None" else x for x in player_y]
player_y = [-float(x) for x in player_y]

player_x = [0 if x == "None" else x for x in player_x]
player_x = [float(x) for x in player_x]

# plt.plot(ball_y, label="Ball (y)")
# plt.plot(player_y, label="Player (y)")
# for i in range(len(replay_bool)):
#     if replay_bool[i].rstrip() == "True":
#         plt.axvline(x=i, ymin=0, ymax=1000, color='red', linestyle='-', linewidth=0.1, alpha=0.7)

# plt.legend()
# plt.show()

for i in range(len(replay_bool)):
    if replay_bool[i].rstrip() == "False":
        plt.scatter(player_x[i], player_y[i], color="r")
        plt.scatter(ball_x[i], ball_y[i], color="g")
plt.show()