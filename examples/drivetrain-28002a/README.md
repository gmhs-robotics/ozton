# Drive the 28002A drivetrain in Ozton Hub

Drive a six-motor VEX V5 drivetrain in a 3D practice field. Ozton runs the Rust robot program against its simulator, using the drivetrain model's motor assignments, gearing and wheel contacts.

1. Download and install Ozton Hub for your OS from [GitHub Releases](https://github.com/gmhs-robotics/ozton/releases). Start with the [installation guide](../../docs/releases.md) if you need help choosing an asset.
2. Clone the release tag that matches your download. Replace `<release-tag>` with the tag on the download page, including the leading `v`. You can also extract the **Source code (zip)** asset from that page.

   ```sh
   git clone --branch <release-tag> https://github.com/gmhs-robotics/ozton.git
   ```

3. In Hub, choose **Open** and select `ozton/examples/drivetrain-28002a/Cargo.toml`.
4. Choose **Field → + Source → Simulation → Drive bundled demo**. The release includes the executable for this example. Rust, Xcode, Visual Studio build tools, Onshape credentials and a physical robot are optional for this demo.
5. Click the field, hold **W** to drive forward, and press **←** or **→** to steer. **S** reverses. Release the keys to stop sending motion inputs. Choose **Stop & review** to save the run and open its replay.

To try changes to the Rust program, install the [build prerequisites](../../docs/releases.md#install-or-upgrade) and use **Start practice** to compile and run your project. **Drive bundled demo** uses the stock firmware supplied with your Hub download.
