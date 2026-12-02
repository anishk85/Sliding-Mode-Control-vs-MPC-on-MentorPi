-- Localization on a FROZEN map (lab1.pbstream). Map stays fixed: only last 3 live submaps kept.
include "mentorpi_2d.lua"
TRAJECTORY_BUILDER.pure_localization_trimmer = { max_submaps_to_keep = 3 }
POSE_GRAPH.optimize_every_n_nodes = 20                     -- correct against map more often
POSE_GRAPH.constraint_builder.sampling_ratio = 0.5         -- try more scan-to-map matches
POSE_GRAPH.global_sampling_ratio = 0.01                    -- occasional global relocalization search
return options
