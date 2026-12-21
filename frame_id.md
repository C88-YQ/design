# Frame ID

## 1. Background

1. Default frame ID resolution is inconsistent across Gazebo systems and sensors. This can confuse users and increase the learning curve.
   1. `DiffDrive`, `AckermannSteering`, `MecanumDrive`, `SwerveDrive`, `TrackedVehicle`, and `OdometryPublisher` publish TF messages using `gz::msgs::Pose_V`. The first five systems use `{model_name}/odom` as the default `frame_id` and `{model_name}/{canonical_link_name}` as the default `child_frame_id`. `OdometryPublisher` uses `{model_name}/odom` and `{model_name}/base_footprint`, respectively.
   2. Sensors publish data messages with a `frame_id` in the header. The default value is the scoped name of the sensor entity, separated by `::` (e.g., `robot1::imu_link::imu`).
   3. `PosePublisher` can publish poses of different entities associated with the model to which it is attached. These include the poses of `links`, `sensors` ,`visuals`, and `collisions` relative to their parent entities, as well as the poses of nested `models` relative to their parent models. The message type can be either `gz::msgs::Pose_V` or `gz::msgs::Pose`, depending on the `use_pose_vector_msg` parameter.

2. In multi-robot scenarios, **the same SDF file** may be **reused** to spawn multiple robots. Although topics are separated by namespaces, frame IDs in the messages may still **conflict**. To represent all robots in a single TF tree in ROS, additional ROS nodes are needed to rewrite these frame IDs.

For these reasons, the goal is to provide a flexible, simple, and easy-to-use solution that meets most user needs while improving consistency across Gazebo systems.

## 2. Design Principles

1. Maintain backward compatibility and avoid breaking changes.
2. Consider common ROS conventions and use cases, since TF and frame IDs are more widely used in ROS than in Gazebo.
3. Keep frame ID resolution rules simple and easy to understand.

## 3. Gazebo vs. ROS: Structural Differences

In ROS, `robot_state_publisher` is commonly used to publish transforms based on a **URDF** file. URDF is therefore a good starting point for understanding TF in ROS.

In Gazebo, **SDF** is commonly used to describe relationships within robots and between robots and the world. SDF is therefore a good starting point for understanding poses in Gazebo.

***Comparing URDF and SDF helps identify how Gazebo poses can be converted to ROS TF messages and where the main differences lie.***

In ROS, a robot's TF tree mainly describes transforms between `links`. In Gazebo, `links`, `models`, `sensors`, `visuals`, and `collisions` all have poses. `PosePublisher` can publish poses for supported entity types.

Although `visuals` and `collisions` exist in URDF, they are rarely represented as separate frames in a TF tree. Therefore, they are not the main focus of this design.

`models` and `sensors`, on the other hand, have no direct equivalents in URDF. The [README](https://github.com/ros/sdformat_urdf/blob/rolling/sdformat_urdf/README.md) of `sdformat_urdf`, an official tool for converting SDF to URDF, also states that nested models are not supported. However, both models and sensors can significantly affect the spatial relationships between links in a ROS TF tree. Therefore, they cannot be ignored in this design.

***How models and sensors should be represented in a TF tree is therefore a key design question in the proposed design.***

## 4. Proposed Design
The proposed design consists of two complementary mechanisms:

1. **Frame ID Policies in `gz-sim`**: Provide consistent frame ID resolution rules across Gazebo systems and sensors, reducing the need for manual configuration.
2. **Frame ID Rewriting in `ros_gz_bridge`**: Allow users to customize frame IDs when the resolution rules do not meet their specific requirements.

Frame ID policies aim to cover common use cases automatically, while frame ID rewriting provides additional flexibility. By combining these two mechanisms, most user requirements can be met with minimal manual configuration.

### 4.1 Frame ID Policies

#### 4.1.1 ***Overview:*** Introduce 4 policies, each defining a different way to resolve frame IDs.

#### 4.1.2 ***Policy Configuration***

1. **Scope**

   The frame ID policy is configured at the world level and applies to all supported systems and sensors within that world.

2. **Configuration Methods**

   The policy can be specified in the world SDF or through a command-line option when launching Gazebo.
   - SDF Configuration
      ```xml
      <world name="empty">
         <gz:policies>
          <frame_ids>legacy</frame_ids>
        </gz:policies>
        ...
      </world>
      ```
   - Command-line Configuration
      ```bash
      gz sim --policy frame_ids=<policy> world.sdf
      ```
   The command-line option allows users to select a different policy without modifying existing SDF files.

3. **Default Policy and Configuration Priority**

   - The `legacy` policy is initially used by default to maintain backward compatibility.
   - In the next major release, `legacy` will be deprecated and `local` will become the default policy.
   - The `legacy` policy will be removed in a subsequent major release.
   - Command-line configuration takes precedence over the world SDF configuration.


#### 4.1.3 ***Common Resolution Rules***

The following rules apply to the `local`, `namespaced`, and `scoped` policies. The `legacy` policy retains the existing behavior for backward compatibility.

1. **Absolute and Relative Frame IDs**

   Custom frame IDs are classified into two types:
   - **Absolute:** Starts with `/`. No prefix is added.
   - **Relative:** Does not start with `/`. The frame ID is resolved according to the selected policy.

   Leading slashes are removed from the final resolved frame ID.

2. **Global Frames**

   A separate policy for global frames may be introduced in the future. This policy would allow users to specify a set of global frame IDs (e.g., `world`, `earth`, and `map`). If a frame ID matches any of these specified frame IDs, no prefix is added, regardless of the selected frame ID resolution policy.

   For now, no special treatment is applied to these frame IDs. Users can achieve the same behavior by specifying absolute frame IDs.

#### 4.1.4 ***Policy-Specific Resolution Rules***

1. **`legacy` (Planned for Deprecation)**

   ***Motivation:*** Maintain backward compatibility and allow existing applications to continue working without modification.

   ***Resolution Rule:*** Keep the existing frame ID resolution rules.

   ***Deprecation Plan:*** Deprecate `legacy` in `gz-sim 12`, with `local` becoming the default policy, and remove support for `legacy` in `gz-sim 13`.

2. **`local`**

   ***Motivation:*** Simplify ROS integration, especially for single-robot applications. Using local names allows frame IDs to more easily match the frame names in a TF tree generated from URDF.

   ***Resolution Rule:*** Use only the local name, without a prefix.

   1. If the user specifies a frame ID, use the custom frame ID directly.

   2. If the user does not specify a frame ID:

      1. `DiffDrive` and similar systems:
         - `frame_id`: `odom`
         - `child_frame_id`: `{canonical_link_name}`

      2. `OdometryPublisher`,:
         - `frame_id`: `odom`
         - `child_frame_id`: `{model_name}`

      3. Sensors: `{sensor_name}`

      4. `PosePublisher`: `{entity_name}`

3. **`namespaced`**

   ***Motivation:*** Simplify multi-robot integration. The same model can be reused for multiple robots, while namespace prefixes prevent frame ID conflicts between robots.

   ***Resolution Rule:*** Use the namespace (`ns`) as a prefix for the local name.

   1. If the user specifies a frame ID:

      1. **Absolute:** 

         Use the custom frame ID without adding a prefix. 

      2. **Relative:**

         1. `DiffDrive`, `OdometryPublisher`, and sensors:

            `{ns}/{custom_frame_id}`

            > Currently, only models support namespaces. Namespace resolution starts from the plugin's attached entity, the sensor entity, or the link entity and recursively traverses the entity hierarchy. Namespaces are collected only from model entities.

         2. `PosePublisher`:

            This system does not support custom frame IDs.

   2. If the user does not specify a frame ID:

      1. `DiffDrive` and similar systems:

         - `frame_id`: `{ns}/odom`
         - `child_frame_id`: `{ns}/{canonical_link_name}`

      2. `OdometryPublisher`,:
         - `frame_id`: `{ns}/odom`
         - `child_frame_id`: `{ns}/{model_name}`

      3. Sensors: `{ns}/{sensor_name}`

      4. `PosePublisher`: `{ns}/{entity_name}`

4. **`scoped`**

   ***Motivation:*** Address the inconsistencies in the legacy behavior by providing a consistent frame naming scheme based on the Gazebo entity hierarchy. This may be more useful for applications that do not use ROS or have their own mechanisms for converting Gazebo poses to ROS TF messages.

   ***Resolution Rule:*** Use the scoped name separated by `/` as the frame ID.

   1. If the user specifies a frame ID:

      1. **Absolute:**

         Use the custom frame ID without adding a prefix. 

      2. **Relative:**

         1. `DiffDrive`, `OdometryPublisher`, and similar systems:

            - `frame_id`: `{ScopedName(model)}/{custom_frame_id}`
            - `child_frame_id`: `{ScopedName(model)}/{custom_child_frame_id}`

         2. Sensors: `{ScopedName(sensor_parent)}/{custom_frame_id}`

            `sensor_parent` refers to the immediate parent entity of the sensor, which can be either a link or a joint.

         3. PosePublisher:

            This system does not support custom frame IDs.

   2. If the user does not specify a frame ID:

      1. `DiffDrive` and similar systems:
         - `frame_id`: `{ScopedName(model)}/odom`
         - `child_frame_id`: `{ScopedName(link)}`

      2. `OdometryPublisher`:
         - `frame_id`: `{ScopedName(model)}/odom`
         - `child_frame_id`: `{ScopedName(model)}`

      3. Sensors: `{ScopedName(sensor)}`

      4. PosePublisher: `{ScopedName(entity)}`

#### 4.1.5 ***Sensor Frame ID Handling***

1. **Background and Motivation**

   URDF does not have a native sensor entity. In common ROS applications, a dedicated link is often used to represent the sensor frame, allowing `robot_state_publisher` to publish the corresponding transform based on the URDF.

   In SDF, however, sensors are separate entities and may be attached to either links or joints (e.g., force-torque sensors). They may also have pose offsets relative to their parent entities. Therefore, using the parent entity name as the default sensor frame ID may not correctly represent the actual sensor frame.

   For this reason, the new policies use the sensor entity instead of its parent entity to resolve the default frame ID, unless an applicable reference frame is available.

   However, additional handling is needed to simplify integration with URDF-based ROS applications.

   > Some cameras currently use a single frame ID for both images and point clouds, even though point clouds follow the X-forward convention while ROS expects images to reference a Z-forward optical frame.
   >
   > Several existing issues and PRs have discussed and explored potential solutions to this problem. As part of future work, we plan to revisit this issue and explore possible solutions once the overall frame ID design is largely finalized.

2. **URDF-first Workflow**

   **Problem:**

   When a URDF model is used in both Gazebo and ROS, two issues need to be considered:

   1. **Sensor Pose Offset:** If a sensor has a pose offset relative to its parent link, the sensor frame and the parent link frame represent different coordinate frames. Therefore, the parent link name cannot be directly used as the sensor frame ID.

   2. **Fixed Joint Lumping:** During URDF-to-SDF conversion, the original parent link of a sensor may be merged into another link. As a result, both the parent link and the relative sensor pose may change in the converted SDF. However, `robot_state_publisher` still builds the TF tree based on the original URDF.

   **Proposed Solution:**

   During fixed joint lumping, the URDF-to-SDF converter already preserves the original URDF link as an SDF `<frame>`.

   Use the existing `relative_to` attribute of the sensor's `<pose>` element to preserve the original URDF reference frame and relative sensor pose without introducing a new SDF element.

   This allows Gazebo to determine whether the sensor frame coincides with the reference frame and, where applicable, use the reference frame for default frame ID resolution.

   **URDF-to-SDF Conversion**

   The following rules apply before fixed joint lumping, regardless of whether fixed joint lumping is enabled or a custom `<frame_id>` is specified.

   Any explicitly specified `<frame_id>` is preserved during conversion.

   1. **Sensor without an explicitly specified `relative_to` attribute**

      Set the `relative_to` attribute of the sensor's `<pose>` element to the original URDF parent entity name (either a link or a joint) and preserve the original relative pose.

      If no `<pose>` element is specified, generate one with an identity transform.

      * **Sensor without a pose offset relative to its original parent link**

         **Example:**

         Original URDF:

         ```xml
         <robot name="robot">
           <link name="base_link"/>
           <joint name="base_sensor_joint" type="fixed">
             <parent link="base_link"/>
             <child link="imu_link"/>
             <origin xyz="0 0 0.2" rpy="0 0 0"/>
           </joint>
           <link name="imu_link"/>
           <gazebo reference="imu_link">
             <sensor name="imu" type="imu"/>
           </gazebo>
         </robot>
         ```

         Converted SDF (fixed joint lumping enabled):

         ```xml
         <model name="robot">
           <link name="base_link">
             <sensor name="imu" type="imu">
               <pose relative_to="imu_link">0 0 0 0 0 0</pose>
             </sensor>
           </link>
           <frame name="base_sensor_joint" attached_to="base_link">
             <pose>0 0 0.2 0 0 0</pose>
           </frame>
           <frame name="imu_link" attached_to="base_sensor_joint"/>
         </model>
         ```

         Converted SDF (fixed joint lumping disabled):

         ```xml
         <model name="robot">
           <link name="base_link"/>
           <joint name="base_sensor_joint" type="fixed">
             <parent>base_link</parent>
             <child>imu_link</child>
             <pose relative_to="base_link">0 0 0.2 0 0 0</pose>
           </joint>
           <link name="imu_link">
             <pose relative_to="base_sensor_joint">0 0 0 0 0 0</pose>
             <sensor name="imu" type="imu">
               <pose relative_to="imu_link">0 0 0 0 0 0</pose>
             </sensor>
           </link>
         </model>
         ```

         When fixed joint lumping is enabled, the sensor is moved to `base_link`, while `imu_link` is preserved as an SDF `<frame>`.

         In both cases, the sensor pose remains expressed relative to `imu_link`, and the sensor frame coincides with the `imu_link` frame.

         Under the `local` policy, the resulting sensor frame ID is `imu_link`, which matches the corresponding frame in the TF tree published by `robot_state_publisher`. No additional transform is required for the sensor.

      * **Sensor with a pose offset relative to its original parent link**

         If no custom `<frame_id>` is specified, emit a warning during conversion to inform the user that an additional transform may be required for ROS integration.

         **Example:**

         Original URDF:

         ```xml
         <robot name="robot">
           <link name="base_link"/>
           <joint name="base_sensor_joint" type="fixed">
             <parent link="base_link"/>
             <child link="imu_link"/>
             <origin xyz="0 0 0.2" rpy="0 0 0"/>
           </joint>
           <link name="imu_link"/>
           <gazebo reference="imu_link">
             <sensor name="imu" type="imu">
               <pose>0 0 0.1 0 0 0</pose>
             </sensor>
           </gazebo>
         </robot>
         ```

         Converted SDF (fixed joint lumping enabled):

         ```xml
         <model name="robot">
           <link name="base_link">
             <sensor name="imu" type="imu">
               <pose relative_to="imu_link">0 0 0.1 0 0 0</pose>
             </sensor>
           </link>
           <frame name="base_sensor_joint" attached_to="base_link">
             <pose>0 0 0.2 0 0 0</pose>
           </frame>
           <frame name="imu_link" attached_to="base_sensor_joint"/>
         </model>
         ```

         The original reference frame and relative sensor pose are preserved during conversion. The sensor remains 0.1 m above `imu_link` and 0.3 m above `base_link`.

         Since the sensor has a pose offset relative to `imu_link`, using `imu_link` as the sensor frame ID would be incorrect.

         Under the `local` policy, the resulting sensor frame ID is `imu`. However, the TF tree published by `robot_state_publisher` only contains `imu_link` but does not contain `imu`. A warning is therefore emitted during URDF-to-SDF conversion to inform the user that an additional transform from `imu_link` to `imu` is required to represent the actual sensor frame in ROS.

   2. **Sensor with an explicitly specified `relative_to` attribute**

      If the user explicitly specifies `relative_to`, preserve the reference frame specified by `relative_to` and the pose values specified in `<pose>` without modification during URDF-to-SDF conversion.

      If `<gazebo reference="...">` and `<pose relative_to="...">` refer to different frames, emit a warning about the potential implications for frame ID resolution.

      **Example:**

      ```xml
      <gazebo reference="imu_link">
        <sensor name="imu" type="imu">
          <pose relative_to="base_link">0 0 0 0 0 0</pose>
        </sensor>
      </gazebo>
      ```

      In this case, the sensor is attached to `imu_link`, while its pose is expressed relative to `base_link`.

      Since `base_link` may be used as the default sensor frame ID, users can explicitly specify `<frame_id>` to override this behavior.

   **Sensor Frame ID Resolution in Gazebo**

   An explicitly specified `<frame_id>` takes precedence and is resolved according to the selected policy.

   If no `<frame_id>` is specified, the reference frame specified by `relative_to` is considered for default frame ID resolution when all of the following conditions are met:

   - The sensor is attached to a link.
   - The `relative_to` attribute is non-empty.
   - The sensor pose relative to the reference frame is an identity transform.

   For sensors attached to joints (e.g., force-torque sensors), `relative_to` is not considered for default frame ID resolution, since `robot_state_publisher` does not publish joint names as TF frames. Users can explicitly specify `<frame_id>` to select the desired reference frame.

   The following rules apply to each policy:

   | Policy | Default Sensor Frame ID |
   | --- | --- |
   | `legacy` | Retain the existing behavior for backward compatibility. |
   | `local` | Use the reference frame name if all the above conditions are met. Otherwise, use the sensor name. |
   | `namespaced` | Prepend the resolved namespace to the default frame ID determined by the `local` policy. |
   | `scoped` | Use the scoped name of the sensor entity, regardless of `relative_to`. |

   These frame ID resolution rules apply to both native SDF models and models converted from URDF.

3. **SDF-first Workflow**

   If users create an SDF model first and then create a corresponding URDF for ROS integration, they can use a link with the same name and pose as the sensor in the SDF.

   For example:

   Original SDF:

   ```xml
   <model name="robot">
     <link name="base_link">
       <sensor name="imu" type="imu">
         <pose>0 0 0.2 0 0 0</pose>
       </sensor>
     </link>
   </model>
   ```

   Corresponding URDF:

   ```xml
   <robot name="robot">
     <link name="base_link"/>
     <joint name="base_sensor_joint" type="fixed">
       <parent link="base_link"/>
       <child link="imu"/>
       <origin xyz="0 0 0.2" rpy="0 0 0"/>
     </joint>
     <link name="imu"/>
     <gazebo reference="imu">
       <sensor name="imu" type="imu"/>
     </gazebo>
   </robot>
   ```

   The `imu` link in the URDF has the same name and pose as the `imu` sensor in the SDF.

   Under the `local` policy, the sensor frame ID is `imu`, which matches the corresponding frame in the TF tree published by `robot_state_publisher`.

   Therefore, no additional frame ID configuration or transform publisher is required for the sensor.

#### 4.1.6 ***Design Considerations***

1. **Leading Slashes**

   A leading `/` provides a simple way for users to prevent a prefix from being added to a custom frame ID.

   However, leading slashes are not supported as part of frame IDs in ROS TF2. Keeping them in the resolved frame IDs could cause compatibility issues with ROS applications.

   Therefore, the leading `/` is only used to indicate an absolute frame ID during frame ID resolution and is removed from the beginning of the resolved frame ID.

2. **Global Frames**

   Frame names such as `world`, `earth`, and `map` are commonly used as global reference frames. However, they are not necessarily shared by all robots. For example, different robots may have their own `map` frames in a multi-robot application.

   Automatically treating certain frame names as global would introduce exceptions to the resolution rules and may not meet all user requirements.

   Since absolute frame IDs already provide a way to prevent prefixes from being added, no special treatment is needed at this stage.

   A configurable list of global frame IDs may be considered in the future to simplify the migration of existing SDF models without requiring users to modify individual frame IDs.

3. **`OdometryPublisher`**

   Currently, `OdometryPublisher` uses `{model_name}/base_footprint` as the default `child_frame_id`, regardless of whether a link named `base_footprint` exists in the model.

   However, `base_footprint` is a naming convention in ROS rather than a guaranteed frame in Gazebo. Even if a `base_footprint` link is defined in the URDF, it may be merged into another link during fixed joint lumping. Moreover, its pose may differ from the actual frame used to compute odometry. In this case, using `base_footprint` as the `child_frame_id` can be misleading.

   Since `OdometryPublisher` computes odometry based on the pose of the model frame, it uses the model name instead of the hard-coded `base_footprint` as the basis for the default `child_frame_id` under the `local`, `namespaced`, and `scoped` policies. This better reflects the pose being published.

   The `legacy` policy retains the existing behavior for backward compatibility.

4. **`PosePublisher`**

   Consider the following example under the `namespaced` policy:

   ```xml
   <model name="robot" namespace="{name}">
     <link name="arm"/>
   </model>
   ```

   This example results in the transform `robot/robot -> robot/arm`. The repetition of `robot` in `robot/robot` may seem unnecessary. However, the proposed design keeps the namespace instead of removing it to avoid repetition (The underlying issue is that ROS TF and URDF do not have a dedicated model entity).

   The reasons are:

   1. The namespace `robot` defines a scope, while the model name `robot` identifies an entity. They have the same string value in this example, but represent different concepts.

   2. Removing the namespace in this special case would make the policy more complex. Users would need to understand when a namespace is kept and when it is removed. This would make the policy harder to learn and use.

   3. Users who want to avoid this repetition can rewrite frame IDs using **Frame ID Rewriting** (Section 4.2), use different values for the namespace and model name, or select another policy. They can also use `robot_state_publisher` with joint states instead of `PosePublisher` to build a complete robot TF tree in ROS.

#### 4.1.7 ***Implementation Steps:***

- [PR1](https://github.com/gazebosim/gz-sensors/pull/703) (`gz-sensors`): [DONE] Fix a bug where the frame ID parameter of some sensors has no effect.
- PR2 (`gz-sensors`): Remove support for the deprecated `<gz_frame_id>`.
- PR3 (`sdformat`): Preserve the original sensor reference frame and relative pose using `relative_to` during URDF-to-SDF conversion.
- PR4 (`gz-sim`): Add utility functions and unit tests for frame ID resolution based on the selected policy.
- PR5 (`gz-sim`): Add policy support and unit tests for `DiffDrive`, `AckermannSteering`, `MecanumDrive`, `SwerveDrive`, `TrackedVehicle`, and `OdometryPublisher`.
- PR6 (`gz-sim`): Add frame ID policy support and corresponding unit tests for sensors.
- PR7 (`gz-sim`): Add frame ID policy support and unit tests for `PosePublisher`.
- PR8 (`gz-sim`): Add support for configuring the frame ID policy through SDF and command-line options.
- PR9 (`gz-sim`): Decouple entity lookup in `VisualizeFrustum` from the frame ID to support custom frame IDs and the new frame ID policies.

### 4.2 Frame ID Rewriting

#### 4.2.1 ***Background and Motivation***

Although frame ID policies aim to cover common use cases, they may not meet all user requirements. Additional flexibility is needed to allow users to customize frame IDs without modifying the original SDF files or adding extra ROS nodes.

Currently, `ros_gz_bridge` provides the `override_frame_id` parameter. However, this mechanism has several limitations:

1. It overrides the original frame ID with a fixed value, rather than modifying it based on its original value.
2. It does not provide a way to override `child_frame_id`.
3. It cannot override the frame IDs of individual transforms contained in a `gz::msgs::Pose_V` message.
4. The same frame ID may appear in messages published on multiple topics. Users need to configure the override individually for each corresponding bridge, which requires repetitive manual configuration and may lead to inconsistent frame IDs across messages.

To address these limitations, a more flexible frame ID rewriting mechanism is proposed, supporting exact frame ID replacement and prefix addition, with optional regular expression support for more complex use cases.

#### 4.2.2 ***Rewriting Rules***

1. Each rewriting rule consists of two required parameters:

   - `from`: A regular expression used to match the entire original frame ID. Frame IDs that do not contain regular expression special characters can also be specified directly.
   - `to`: A replacement string that can be either a fixed frame ID or a string referencing captured groups in the regular expression.

2. If a frame ID matches `from`, it is rewritten according to the `to` string. Otherwise, it remains unchanged.

3. The rewriting mechanism applies to both `frame_id` and `child_frame_id`, including those contained in nested messages such as `gz::msgs::Pose_V`.

4. Frame ID rewriting is performed on ROS messages after Gazebo-to-ROS message conversion and before publication. This ensures that rewriting rules operate on the converted frame IDs, including any existing normalization such as the conversion of `::` to `/`.

5. If `override_frame_id` is configured for a bridge, frame ID rewriting is skipped for that bridge. The existing override behavior takes precedence to maintain backward compatibility.

6. Rewriting rules are evaluated in the order in which they are specified. For each frame ID, only the first rule that satisfies both the `from` and scope matching conditions is applied.

**Examples:**

1. **Simple Frame ID Replacement**

   Replace a specific frame ID without using regular expression syntax.

   ```yaml
   from: "robot1/robot1"
   to: "robot1"
   ```

   | Original Frame ID | Rewritten Frame ID |
   | --- | --- |
   | `robot1/robot1` | `robot1` |
   | `robot1/base_link` | `robot1/base_link` |
   | `robot2/robot2` | `robot2/robot2` |

2. **Regular-expression-based Replacement**

   Remove the `robot1/` prefix from all matching frame IDs.

   ```yaml
   from: "^robot1/(.*)$"
   to: "$1"
   ```

   | Original Frame ID | Rewritten Frame ID |
   | --- | --- |
   | `robot1/odom` | `odom` |
   | `robot1/base_link` | `base_link` |
   | `robot2/base_link` | `robot2/base_link` |

With full-string matching, users can directly specify a frame ID for simple replacement or use regular expressions to rewrite multiple frame IDs with a single rule, without configuring each frame ID individually.

#### 4.2.3 ***Configuration***

1. **YAML Configuration Format**

   Frame ID rewriting rules are configured globally in `ros_gz_bridge` through the existing YAML configuration file.

   To support global rewriting rules, the existing YAML configuration format is extended to accept a top-level mapping with the following optional keys:

   - `bridges`: A sequence of bridge configurations using the existing bridge entry format.
   - `remap_frame_ids`: A sequence of frame ID rewriting rules.

   For backward compatibility, the existing top-level YAML sequence remains supported and is treated as equivalent to a sequence specified under the `bridges` key.

   **Existing Configuration Format:**

   ```yaml
   - ros_topic_name: "/robot1/odom"
     gz_topic_name: "/robot1/odom"
     ros_type_name: "nav_msgs/msg/Odometry"
     gz_type_name: "gz.msgs.Odometry"
     direction: GZ_TO_ROS
   ```

   **Equivalent Extended Configuration Format:**

   ```yaml
   bridges:
     - ros_topic_name: "/robot1/odom"
       gz_topic_name: "/robot1/odom"
       ros_type_name: "nav_msgs/msg/Odometry"
       gz_type_name: "gz.msgs.Odometry"
       direction: GZ_TO_ROS
   ```

   **Extended Configuration with Frame ID Rewriting:**

   ```yaml
   bridges:
     - ros_topic_name: "/robot1/odom"
       gz_topic_name: "/robot1/odom"
       ros_type_name: "nav_msgs/msg/Odometry"
       gz_type_name: "gz.msgs.Odometry"
       direction: GZ_TO_ROS

   remap_frame_ids:
     - from: "robot1/robot1"
       to: "robot1"
   ```

   Since both keys are optional, users can also specify `remap_frame_ids` without specifying `bridges`. This allows rewriting rules to be configured independently of how bridges are created, including through command-line arguments or automated bridging.

2. **Rewriting Rule Scope**

   In addition to `from` and `to`, each rewriting rule can contain an optional `scope` parameter to restrict its application to specific topics or message types.

   The following parameters are supported within `scope`:

   - `gz_topics`: A list of regular expressions used to match Gazebo topic names.
   - `gz_types`: A list of fully qualified Gazebo message type names.

   Topic names are matched against the entire topic name using regular expressions. Message type names are matched exactly.

   If `scope` is not specified, the rewriting rule applies to all supported messages bridged from Gazebo to ROS.

   If multiple matching conditions are specified within `scope`:

   - At least one entry within each specified list must match (OR).
   - All specified lists must satisfy their matching conditions (AND).
   - Unspecified lists do not restrict the scope.

   **Example:**

   ```yaml
   remap_frame_ids:
     # Apply to all supported bridged messages
     - from: "robot1/robot1"
       to: "robot1"

     # Apply to specific Gazebo topics
     - from: "robot2/(.*)"
       to: "$1"
       scope:
         gz_topics:
           - "/robot2/odom"
           - "/robot2/tf"

     # Apply to Gazebo topics matching a regular expression
     - from: "^robot3/(.*)$"
       to: "$1"
       scope:
         gz_topics:
           - "/robot3/.*"

     # Apply to a specific Gazebo message type
     - from: "imu_sensor"
       to: "imu_link"
       scope:
         gz_types:
           - "gz.msgs.IMU"

     # Combine topic and message type matching
     - from: "^robot4/(.*)$"
       to: "$1"
       scope:
         gz_topics:
           - "/robot4/.*"
         gz_types:
           - "gz.msgs.IMU"
   ```

   This allows users to configure rewriting rules in a single place while restricting the application scope of individual rules when necessary.

#### 4.2.4 ***Implementation Steps***

- PR1 (`ros_gz`): Implement frame ID rewriting based on exact string matching in `ros_gz_bridge`.
- PR2 (`ros_gz`): Extend the frame ID rewriting mechanism with optional regular expression support.

## 5. Future Work

1. **Camera Optical Frame Handling:** Explore solutions to address the different frame conventions required by camera images and point clouds.

## 6. Summary

Frame ID policies and frame ID rewriting provide two complementary mechanisms for frame ID management.

Frame ID policies allow users to apply a common set of resolution rules to all supported systems and sensors within a world, while frame ID rewriting provides additional flexibility when these rules do not meet specific user requirements.

By combining these two mechanisms, most user requirements can be met with minimal manual configuration while maintaining backward compatibility.
