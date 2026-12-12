import fs from "fs";
import { network } from "hardhat";

async function main() {
    const destino = process.env.DESTINO;
    const monto = process.env.MONTO ?? "1000";

    if (!destino) {
        throw new Error("Define la variable de entorno DESTINO con la direccion destino.");
    }

    const { ethers } = await network.connect();
    const [robotWallet] = await ethers.getSigners();

    const RobotToken = await ethers.getContractFactory("RobotToken");
    const deployments = JSON.parse(
        fs.readFileSync("deployments.json", "utf-8")
    );
    const robotToken = RobotToken.attach(deployments.robotToken).connect(robotWallet);

    console.log(`Transfiriendo ${monto} RBT de ${robotWallet.address} a ${destino}...`);

    const tx = await robotToken.transfer(destino, ethers.parseEther(monto));
    await tx.wait();

    const saldo = await robotToken.balanceOf(destino);
    console.log("Transaccion:", tx.hash);
    console.log(`Saldo actual de ${destino}:`, ethers.formatEther(saldo), "RBT");
}

main().catch((error) => {
    console.error(error);
    process.exitCode = 1;
});
