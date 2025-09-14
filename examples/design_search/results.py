from PIL import Image
import argparse
import ast
from design_search import presimulate, simulate, make_graph, build_normalized_robot, make_initial_graph
import mcts
import numpy as np
import pandas as pd
import pyrobotdesign as rd
import tasks
from viewer import *

def finalize_robot(robot):
  for link in robot.links:
    link.label = ""
    link.joint_label = ""
    if link.shape == rd.LinkShape.NONE:
      link.shape = rd.LinkShape.CAPSULE
      link.length = 0.1
      link.radius = 0.025
      link.color = [1.0, 0.0, 1.0]
    if link.joint_type == rd.JointType.NONE:
      link.joint_type = rd.JointType.FIXED
      link.joint_color = [1.0, 0.0, 1.0]

def make_robot_from_rule_sequence(rule_sequence, rules):
  graph = make_graph(rules, rule_sequence)
  robot = build_normalized_robot(graph)
  finalize_robot(robot)
  return robot

def get_robot_image(robot, task):
  sim = rd.BulletSimulation(task.time_step)
  task.add_terrain(sim)
  viewer = rd.GLFWViewer()
  if robot is not None:
    robot_init_pos, _ = presimulate(robot)
    # Rotate 180 degrees around the y axis, so the base points to the right
    sim.add_robot(robot, robot_init_pos, rd.Quaterniond(0.0, 0.0, 1.0, 0.0))
    robot_idx = sim.find_robot_index(robot)

    # Get robot position and bounds
    base_tf = np.zeros((4, 4), order='f')
    lower = np.zeros(3)
    upper = np.zeros(3)
    sim.get_link_transform(robot_idx, 0, base_tf)
    sim.get_robot_world_aabb(robot_idx, lower, upper)
    viewer.camera_params.position = base_tf[:3,3]
    viewer.camera_params.yaw = np.pi / 3
    viewer.camera_params.pitch = -np.pi / 6
    viewer.camera_params.distance = np.linalg.norm(upper - lower)
  else:
    viewer.camera_params.position = [1.0, 0.0, 0.0]
    viewer.camera_params.yaw = -np.pi / 3
    viewer.camera_params.pitch = -np.pi / 6
    viewer.camera_params.distance = 5.0

  viewer.update(task.time_step)
  return viewer.render_array(sim)

def simulate_with_angular_velocity_tracking(robot, task, opt_seed, thread_count, simulation_time=15.0):
  """Run simulation and track object angular velocity and fall time over specified duration.
  
  Returns:
    dict: Contains 'avg_angular_velocity', 'fall_time', 'final_reward', 'success'
  """
  robot_init_pos, has_self_collision = presimulate(robot)
  
  if has_self_collision:
    return {'avg_angular_velocity': 0.0, 'fall_time': None, 'final_reward': None, 'success': False}
  
  # Create simulation
  sim = rd.BulletSimulation(task.time_step)
  task.add_terrain(sim)
  sim.add_robot(robot, robot_init_pos, rd.Quaterniond(0.0, 0.0, 1.0, 0.0))
  robot_idx = sim.find_robot_index(robot)
  
  # Fix robot base for manipulation tasks
  if hasattr(task, 'objective_fn') and hasattr(task.objective_fn, 'rotation_weight'):
    sim.set_robot_fixed_base(robot_idx, True)
  
  # Get trajectory optimization result
  input_sequence, _ = simulate(robot, task, opt_seed, thread_count)
  if input_sequence is None:
    return {'avg_angular_velocity': 0.0, 'fall_time': None, 'final_reward': None, 'success': False}
  
  # Track angular velocity and fall detection
  angular_velocities = []
  fall_time = None
  total_steps = int(simulation_time / task.time_step)
  objective_fn = task.get_objective_fn()
  
  # Get initial object position for fall detection
  prop_count = sim.get_prop_count()
  if prop_count == 0:
    return {'avg_angular_velocity': 0.0, 'fall_time': None, 'final_reward': None, 'success': False}
  
  object_idx = prop_count - 1  # Last prop should be our object
  initial_transform = np.zeros((4, 4), order='f')
  sim.get_prop_transform(object_idx, initial_transform)
  initial_pos = initial_transform[:3, 3]
  initial_z = initial_pos[2]
  
  # Run simulation for specified duration
  step_count = 0
  for j in range(min(input_sequence.shape[1], total_steps // task.interval)):
    for k in range(task.interval):
      if step_count >= total_steps:
        break
        
      sim.set_joint_targets(robot_idx, input_sequence[:,j].reshape(-1, 1))
      task.add_noise(sim, step_count)
      sim.step()
      
      # Get object velocity and position
      object_vel = np.zeros(6)
      sim.get_prop_velocity(object_idx, object_vel)
      angular_vel = object_vel[3:6]  # Angular velocity components
      angular_speed = np.linalg.norm(angular_vel)
      angular_velocities.append(angular_speed)
      
      # Check for fall (object drops below initial Z - threshold or moves too far)
      current_transform = np.zeros((4, 4), order='f')
      sim.get_prop_transform(object_idx, current_transform)
      current_pos = current_transform[:3, 3]
      
      # Fall detection: either Z coordinate drops significantly or moves too far from initial position
      if fall_time is None:
        z_drop = initial_z - current_pos[2]
        horizontal_distance = np.linalg.norm(current_pos[:2] - initial_pos[:2])
        
        if z_drop > 0.1 or horizontal_distance > 0.5:  # Fall thresholds
          fall_time = step_count * task.time_step
      
      step_count += 1
    
    if step_count >= total_steps:
      break
  
  # Calculate metrics
  avg_angular_velocity = np.mean(angular_velocities) if angular_velocities else 0.0
  final_reward = objective_fn(sim)
  
  return {
    'avg_angular_velocity': avg_angular_velocity,
    'fall_time': fall_time,
    'final_reward': final_reward,
    'success': True
  }

def save_robot_video_frames(robot, task, opt_seed, thread_count, save_image_dir,
                            frame_interval):
  input_sequence, _ = simulate(robot, task, opt_seed, thread_count)

  sim = rd.BulletSimulation(task.time_step)
  task.add_terrain(sim)
  viewer = rd.GLFWViewer()
  robot_init_pos, _ = presimulate(robot)
  # Rotate 180 degrees around the y axis, so the base points to the right
  sim.add_robot(robot, robot_init_pos, rd.Quaterniond(0.0, 0.0, 1.0, 0.0))
  robot_idx = sim.find_robot_index(robot)
  
  # Fix robot base for manipulation tasks
  if hasattr(task, 'objective_fn') and hasattr(task.objective_fn, 'rotation_weight'):
    sim.set_robot_fixed_base(robot_idx, True)

  # Get robot position and bounds
  base_tf = np.zeros((4, 4), order='f')
  lower = np.zeros(3)
  upper = np.zeros(3)
  sim.get_link_transform(robot_idx, 0, base_tf)
  sim.get_robot_world_aabb(robot_idx, lower, upper)
  viewer.camera_params.position = base_tf[:3,3]
  viewer.camera_params.yaw = np.pi / 12
  viewer.camera_params.pitch = -np.pi / 12
  #viewer.camera_params.yaw = np.pi / 3
  #viewer.camera_params.pitch = -np.pi / 6
  viewer.camera_params.distance = 2.0 * np.linalg.norm(upper - lower)

  frame_index = 0
  for j in range(input_sequence.shape[1]):
    for k in range(task.interval):
      sim.set_joint_targets(robot_idx, input_sequence[:,j].reshape(-1, 1))
      sim.step()
      sim.get_link_transform(robot_idx, 0, base_tf)
      # Update camera position to track the robot smoothly
      camera_pos = viewer.camera_params.position.copy()
      camera_pos += 4.0 * task.time_step * (base_tf[:3,3] - camera_pos)
      viewer.camera_params.position = camera_pos
      viewer.update(task.time_step)
      if frame_index % frame_interval == 0:
        viewer.render(sim)
        im_data = viewer.render_array(sim)[::-1,:,:]
        im = Image.fromarray(im_data)
        im.save(os.path.join(save_image_dir,
                             f"frame_{frame_index // frame_interval:04}.png"))
      frame_index += 1

def main():
  parser = argparse.ArgumentParser(description="Process robot design search results.")
  parser.add_argument("task", type=str, help="Task (Python class name)")
  parser.add_argument("grammar_file", type=str, help="Grammar file (.dot)")
  parser.add_argument("-j", "--jobs", type=int, required=True,
                      help="Number of jobs/threads")
  parser.add_argument("-f", "--log_file", type=str, required=True,
                      help="MCTS log file")
  parser.add_argument("-t", "--type", type=str)
  parser.add_argument("-d", "--save_image_dir", type=str)
  parser.add_argument("-i", "--iterations", type=int, nargs="+")
  parser.add_argument("-s", "--opt_seed", type=int)
  args = parser.parse_args()

  task_class = getattr(tasks, args.task)
  task = task_class()
  graphs = rd.load_graphs(args.grammar_file)
  rules = [rd.create_rule_from_graph(g) for g in graphs]

  iteration_df = pd.read_csv(args.log_file, index_col=0)

  if args.type == "iterations":
    os.makedirs(args.save_image_dir, exist_ok=True)
    mid_indices = np.arange(0, len(iteration_df) + 1, 1000)
    offset = 10
    for mid_index in mid_indices:
      start_index = max(mid_index - offset, 0)
      end_index = min(mid_index + offset, len(iteration_df))
      for index in range(start_index, end_index):
        rule_seq = ast.literal_eval(iteration_df['rule_seq'][index])
        robot = make_robot_from_rule_sequence(rule_seq, rules)
        im_data = get_robot_image(robot, task)[::-1,:,:]
        im = Image.fromarray(im_data)
        im.save(os.path.join(args.save_image_dir,
                             f"iteration_{index:05}.png"))

  if args.type == "iterations_top":
    os.makedirs(args.save_image_dir, exist_ok=True)
    block_size = 1000
    count = 10
    for start_index in range(0, len(iteration_df), block_size):
      end_index = min(start_index + block_size, len(iteration_df))
      block = iteration_df[start_index:end_index].copy()
      block = block.sort_values(by='result', ascending=False).reset_index()
      for i in range(count):
        row = block.iloc[i]
        rule_seq = ast.literal_eval(row['rule_seq'])
        robot = make_robot_from_rule_sequence(rule_seq, rules)
        im_data = get_robot_image(robot, task)[::-1,:,:]
        im = Image.fromarray(im_data)
        block_index = start_index // block_size
        im.save(os.path.join(args.save_image_dir,
                             f"iteration_{row['iteration']:05}.png"))

  elif args.type == "percentiles":
    os.makedirs(args.save_image_dir, exist_ok=True)
    percentiles = np.linspace(0.0, 1.0, 11)
    offset = 10
    iteration_df.sort_values(by='result')
    for percentile in percentiles:
      mid_index = int(round(percentile * (len(iteration_df) - 1)))
      start_index = max(mid_index - offset, 0)
      end_index = min(mid_index + offset, len(iteration_df))
      for index in range(start_index, end_index):
        rule_seq = ast.literal_eval(iteration_df['rule_seq'][index])
        robot = make_robot_from_rule_sequence(rule_seq, rules)
        im_data = get_robot_image(robot, task)[::-1,:,:]
        im = Image.fromarray(im_data)
        im.save(os.path.join(args.save_image_dir,
                             f"sorted_{index:05}.png"))

  elif args.type == "terrain":
    # Take a screenshot of the terrain alone
    os.makedirs(args.save_image_dir, exist_ok=True)
    im_data = get_robot_image(None, task)[::-1,:,:]
    im = Image.fromarray(im_data)
    im.save(os.path.join(args.save_image_dir,
                         f"terrain_{args.task}.png"))

  elif args.type == "simulate":
    results_df = pd.DataFrame(columns=['task', 'log_file', 'iteration', 'trial', 'result', 
                                     'avg_angular_velocity', 'fall_time', 'final_reward', 'success'])
    for iteration in args.iterations:
      row = iteration_df.iloc[iteration]
      rule_seq = ast.literal_eval(row['rule_seq'])
      
      try:
        robot = make_robot_from_rule_sequence(rule_seq, rules)
        print(f"Running simulations for iteration {iteration}, rule sequence: {rule_seq}")
      except Exception as e:
        print(f"Failed to create robot for iteration {iteration}: {e}")
        continue
      
      for i in range(10):
        # Run detailed simulation with angular velocity tracking
        metrics = simulate_with_angular_velocity_tracking(robot, task, random.getrandbits(32), args.jobs)
        
        print(f"  Trial {i+1}: avg_angular_vel={metrics['avg_angular_velocity']:.4f}, "
              f"fall_time={metrics['fall_time']}, final_reward={metrics['final_reward']:.4f}")
        
        new_row = pd.DataFrame({
            'task': [args.task], 
            'log_file': [args.log_file],
            'iteration': [iteration], 
            'trial': [i],
            'result': [metrics['final_reward']],
            'avg_angular_velocity': [metrics['avg_angular_velocity']],
            'fall_time': [metrics['fall_time']],
            'final_reward': [metrics['final_reward']],
            'success': [metrics['success']]})
        results_df = pd.concat([results_df, new_row], ignore_index=True)

    with open('simulate_results_detailed.csv', 'w') as f:
      results_df.to_csv(f, index=False)
    print(f"Results saved to simulate_results_detailed.csv")

  elif args.type == "video":
    os.makedirs(args.save_image_dir, exist_ok=True)
    row = iteration_df.iloc[args.iterations[0]]
    rule_seq = ast.literal_eval(row['rule_seq'])
    if args.opt_seed is not None:
      opt_seed = args.opt_seed
    else:
      opt_seed = int(row['opt_seed'])
    robot = make_robot_from_rule_sequence(rule_seq, rules)
    save_robot_video_frames(robot, task, opt_seed, args.jobs,
                            args.save_image_dir, frame_interval=4)

if __name__ == '__main__':
  main()
