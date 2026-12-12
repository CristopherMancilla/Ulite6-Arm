import { network } from "hardhat";

async function main() {
    const destino = process.env.DESTINO;
    if (!destino) throw new Error("Define DESTINO");

    const { ethers } = await network.connect();
    const eth = await ethers.provider.getBalance(destino);
    console.log("ETH:", ethers.formatEther(eth));

    const fs = await import("fs");
    const deployments = JSON.parse(fs.readFileSync("deployments.json", "utf-8"));
    const RobotToken = await ethers.getContractFactory("RobotToken");
    const token = RobotToken.attach(deployments.robotToken);
    const rbt = await token.balanceOf(destino);
    console.log("RBT:", ethers.formatEther(rbt));
}

main().catch((e) => { console.error(e); process.exitCode = 1; });
